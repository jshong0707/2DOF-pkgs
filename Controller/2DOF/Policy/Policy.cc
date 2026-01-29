#include "Policy.hpp"
#include "PolicyInput.hpp"

#include <iostream>
#include <vector>
#include <array>
#include <algorithm>   // std::copy, std::fill
#include <cmath>

#include <torch/torch.h>
#include <torch/script.h>
#include <c10/core/InferenceMode.h>


struct Policy::Impl {

    torch::jit::script::Module module;

    Policy_Input  in_last{};
    Policy_Output out_last{};

    //! Network Parameter
    static constexpr int dof = DOF;        // 2
    static constexpr int feat_dim = 9;     // q2 + dq2 + dz + ddz + contact + last_action2
    static constexpr int hist_len = 5;     // t-4:t
    static constexpr int obs_dim  = feat_dim * hist_len; // 45

    // ---- 입력 버퍼 ----
    std::vector<double> q;           // size dof
    std::vector<double> dq;          // size dof
    double base_dz_w  = 0.0;
    double base_ddz_w = 0.0;
    bool contact_flag = false;
    std::vector<double> last_action; // size dof

    // ---- history (t-4:t) ----
    std::array<std::array<float, feat_dim>, hist_len> obs_hist{};
    bool hist_inited = false;

    // obs 텐서 (1, obs_dim)
    torch::Tensor obs_in;

    // output
    Policy_Output out{};

    // Isaac nominal init_state (학습과 동일하게 유지)
    const double q1_nom = 0.785398;
    const double q2_nom = 1.570796;
    const double d_scale = 0.05;
    const double dd_scale = 0.003;
    const double action_scale = 0.1;
    const double qm0 = 0.785398;
    const double qb0 = 0.785398 + 1.570796; //2.356194



    Impl()
    {
        std::string model_path = "../Policy/model/standing_2048_7000.pt";
        module = torch::jit::load(model_path);
        module.eval();
        torch::jit::setGraphExecutorOptimize(false); // 디버그/진단용(필요 없으면 true/제거)

        std::cout << "[Network Model loaded] " << model_path << std::endl;

        q.resize(dof);
        dq.resize(dof);
        last_action.resize(dof);

        // 미리 할당 (할당 최소화)
        obs_in = torch::empty({1, obs_dim}, torch::TensorOptions().dtype(torch::kFloat32));

        // hist 초기값은 0으로
        for (auto &h : obs_hist) {
            h.fill(0.0f);
        }
    }

    void get_policy_input(Policy_Input policy)
    {
        in_last = policy;

        for (int i = 0; i < dof; ++i) {
            q[i] = policy.q[i];
            dq[i] = policy.dq[i];
            last_action[i] = policy.last_action[i];
        }

        base_dz_w  = policy.base_dz_w;
        base_ddz_w = policy.base_ddz_w;
        contact_flag = policy.contact_flag;
    }

    // 최신 feat 한 프레임을 히스토리에 push (shift + append)
    void push_frame(const std::array<float, feat_dim>& feat)
    {
        if (!hist_inited) {
            // 첫 호출 시, t-4:t 모두 같은 값으로 채워서 안정화
            for (auto &h : obs_hist) h = feat;
            hist_inited = true;
            return;
        }

        // shift left: [1]..[4] -> [0]..[3]
        for (int i = 0; i < hist_len - 1; ++i) {
            obs_hist[i] = obs_hist[i + 1];
        }
        obs_hist[hist_len - 1] = feat;
    }
    void build_obs_tensor()
    {
        float* ptr = obs_in.data_ptr<float>();

        int idx = 0;
        for (int t = 0; t < hist_len; ++t) {
            for (int k = 0; k < feat_dim; ++k) {
                ptr[idx++] = obs_hist[t][k];
            }
        }
        // idx == obs_dim 보장
    }

void policy_inference()
{
    c10::InferenceMode guard(true);

    // ---- parallel 그대로 ----
    const double qm  = q[0];
    const double qb  = q[1];
    const double dqm = dq[0];
    const double dqb = dq[1];

    const double last_a1 = last_action[0];
    const double last_a2 = last_action[1];

    // ---- (1) 이번 스텝 feature(9) 구성 ----
    std::array<float, feat_dim> feat{};
    int k = 0;

    // q (2): (q - q_nom)  ※ q1_nom/q2_nom이 parallel 기준 nominal인지 확인 필요
    feat[k++] = static_cast<float>(qm);
    feat[k++] = static_cast<float>(qb);

    // dq (2): scaled
    feat[k++] = static_cast<float>(d_scale * dqm);
    feat[k++] = static_cast<float>(d_scale * dqb);

    // base_dz_w (1): scaled
    feat[k++] = static_cast<float>(d_scale * base_dz_w);

    // base_ddz_w (1): scaled
    feat[k++] = static_cast<float>(dd_scale * base_ddz_w);

    // contact_flag (1): 0/1
    feat[k++] = contact_flag ? 1.0f : 0.0f;

    // last_action (2): parallel 그대로
    feat[k++] = static_cast<float>(last_a1);
    feat[k++] = static_cast<float>(last_a2);

    if (k != feat_dim) {
        std::cerr << "[Policy] feat_dim mismatch: k=" << k << " feat_dim=" << feat_dim << "\n";
    }

    // ---- (2) 히스토리 push & obs tensor 구성 ----
    push_frame(feat);
    build_obs_tensor();

    // ---- (3) forward ----
    auto act_hat = inference_step(obs_in);

    // ---- (4) CPU로 가져오기 + shape 정리 ----
    auto act_cpu = act_hat.to(torch::kCPU).to(torch::kFloat32);
    if (act_cpu.dim() == 2) act_cpu = act_cpu.squeeze(0);  // (2)

    // raw output (2)
    const double u1 = static_cast<double>(act_cpu[0].item<float>());
    const double u2 = static_cast<double>(act_cpu[1].item<float>());

    // ---- (5) 출력 해석: 학습 코드와 동일 ----
    // a = clamp(actions, -1, 1)
    auto clamp01 = [](double x) {
        if (x > 1.0)  return 1.0;
        if (x < -1.0) return -1.0;
        return x;
    };

    const double a0 = clamp01(u1);
    const double a1 = clamp01(u2);

    // qm_des = qm0 + action_scale * a[:,0]
    // qb_des = qb0 + action_scale * a[:,1]
    const double qm_des = qm0 + action_scale * a0;
    const double qb_des = qb0 + action_scale * a1;

    out.action[0] = qm_des;
    out.action[1] = qb_des;

    out_last = out;
}



    torch::Tensor inference_step(const torch::Tensor& obs_tensor)
    {
        std::vector<torch::jit::IValue> inputs;
        inputs.emplace_back(obs_tensor);

        auto out_iv = module.forward(inputs);

        torch::Tensor act_hat;
        if (out_iv.isTuple()) {
            auto tup = out_iv.toTuple();
            if (!tup || tup->elements().empty() || !tup->elements()[0].isTensor()) {
                std::cerr << "[Policy] unexpected tuple output\n";
                return torch::zeros({1, dof}, obs_tensor.options());
            }
            act_hat = tup->elements()[0].toTensor();
        } else if (out_iv.isTensor()) {
            act_hat = out_iv.toTensor();
        } else {
            std::cerr << "[Policy] unexpected output type\n";
            return torch::zeros({1, dof}, obs_tensor.options());
        }

        return act_hat;
    }
};

Policy::Policy() : pimpl_(std::make_unique<Impl>()) {}

Policy::~Policy() = default;

void Policy::get_policy_input(Policy_Input policy)
{
    pimpl_->get_policy_input(policy);
}

void Policy::policy_inference()
{
    pimpl_->policy_inference();
}

Policy_Output Policy::get_policy_output()
{
    return pimpl_->out_last;
}

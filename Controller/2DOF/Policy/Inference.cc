#include "Inference.hpp"
#include <vector>
#include <ATen/ATen.h>
#include <torch/torch.h>
#include <torch/script.h>
#include <c10/core/InferenceMode.h>

struct Inference::Impl {

    torch::jit::script::Module module;

    //! Network Parameter
        const int n = 2;   // DOF
        const int T = 20;  // Sequence Length

    //! Input of the Network
        std::deque<torch::Tensor> hist;

        std::vector<double> q;
        std::vector<double> dq;
        std::vector<double> ddq;        
        std::vector<double> tau_delan;

        torch::Tensor q_in;   //= torch::tensor({{std::sin(time), std::sin(2 * time)}}, torch::kFloat32);
        torch::Tensor dq_in;  //= torch::tensor({{std::cos(time), std::cos(2 * time)}}, torch::kFloat32);
        torch::Tensor ddq_in; // = torch::zeros({1, n});


    Impl() 
    {
        std::string model_path = "../Policy/model/walking_forward_ts.pt";
        module = torch::jit::load(model_path);
        module.eval(); // inference mode
        // module = torch::jit::optimize_for_inference(module);
        std::cout << "[Network Model loaded] " << model_path << std::endl;

        q.resize(2);
        dq.resize(2);
        ddq.resize(2);
        tau_delan.resize(2);

        q_in   = torch::empty({1, n}, torch::kFloat32);
        dq_in  = torch::empty({1, n}, torch::kFloat32);
        ddq_in = torch::empty({1, n}, torch::kFloat32);
    }

    void get_delan_input(DeLaN_Input delan)
    {
        for (int i = 0; i < 2; i++) {
        q[i] = delan.q[i];
        dq[i] = delan.dq[i];
        ddq[i] = delan.ddq[i];
        }
    }

    void DeLaN_Inference()
    {
 
        const auto opts_f32 = torch::TensorOptions().dtype(torch::kFloat32);
        q_in   = torch::tensor(q, opts_f32).unsqueeze(0);
        dq_in  = torch::tensor(dq, opts_f32).unsqueeze(0);
        ddq_in = torch::tensor(ddq, opts_f32).unsqueeze(0);

        auto tau_hat = inference_step();
        auto tau_cpu = tau_hat.squeeze(0).to(torch::kCPU);
    
        
        // std::cout << "[DeLaN] tau_hat = ";
        // for (int j = 0; j < n; ++j)
        //     std::cout << tau_cpu[j].item<float>() << " ";
        // std::cout << std::endl;

        for(int i = 0; i < n; i++)
            tau_delan[i] = tau_cpu[i].item<float>();

    }

    torch::Tensor inference_step()
    {

    // ===== 1) 히스토리 업데이트 =====
        torch::Tensor qdq = torch::cat({q_in, dq_in}, /*dim=*/1); // (1, 2n)
        hist.push_back(qdq);
        if ((int)hist.size() > T) hist.pop_front();

        // ===== 2) qpv 생성 (1, T, 2n) =====
        int fill = T - (int)hist.size();
        std::vector<torch::Tensor> rows;
        rows.reserve(T);
        auto opts = q_in.options();

        for (int i = 0; i < fill; ++i)
            rows.push_back(torch::zeros({2 * n}, opts));
        for (auto &h : hist)
            rows.push_back(h.squeeze(0));
        torch::Tensor qpv = torch::stack(rows).unsqueeze(0); // (1, T, 2n)

        // ===== 3) forward 호출 =====
        std::vector<torch::jit::IValue> inputs;
        inputs.push_back(q_in);
        inputs.push_back(dq_in);
        inputs.push_back(ddq_in);
        inputs.push_back(qpv);

        auto out_iv = module.forward(inputs);
        auto tup = out_iv.toTuple();
        torch::Tensor tau_hat = tup->elements()[0].toTensor(); // (1, n)

        return tau_hat;
    }


};

Inference::Inference() : pimpl_(std::make_unique<Impl>()){}


void Inference::DeLaN_Inference()
{
    pimpl_->DeLaN_Inference();
}

Inference::~Inference() = default;

void Inference::Nograd()
{
    c10::InferenceMode inference_guard(true);
}

void Inference::get_delan_input(DeLaN_Input delan)
{
    pimpl_->get_delan_input(delan);
}

std::vector<double> Inference::get_tau_delan()
{
    return pimpl_->tau_delan;
}



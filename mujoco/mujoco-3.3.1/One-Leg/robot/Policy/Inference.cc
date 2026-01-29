// #include "Inference.hpp"
// #include <vector>
// #include <torch/script.h>
// #include <torch/torch.h>

// struct Inference::Impl {

//     torch::jit::script::Module module;

//     //! Network Parameter
//         const int n = 2;   // DOF
//         const int T = 30;  // Sequence Length

//     //! Input of the Network
//         std::deque<torch::Tensor> hist;

//         torch::Tensor q;   //= torch::tensor({{std::sin(time), std::sin(2 * time)}}, torch::kFloat32);
//         torch::Tensor dq;  //= torch::tensor({{std::cos(time), std::cos(2 * time)}}, torch::kFloat32);
//         torch::Tensor ddq; // = torch::zeros({1, n});


//     Impl() 
//     {
//         std::string model_path = "../Policy/model/DeLaN.pt";
//         module = torch::jit::load(model_path);
//         module.eval(); // inference mode
//         std::cout << "[Network Model loaded] " << model_path << std::endl;
//     }

//     void setinput()
//     {
//         q   = torch::tensor({{0, 0}}, torch::kFloat32);
//         dq  = torch::tensor({{0, 0}}, torch::kFloat32);
//         ddq = torch::zeros({1, n}); 
//     }

// };

// Inference::Inference() : pimpl_(std::make_unique<Impl>()){}

// void Inference::setinput()
// {
//     pimpl_->setinput();
// }

// Inference::~Inference() = default;

#pragma once

#include <iostream>
#include <cmath>
#include <memory>
#include <iostream>
#include <InferenceInput.hpp>
#include <vector>

class Inference
{

public:
    Inference();
    ~Inference();
    void DeLaN_Inference();
    void get_delan_input(DeLaN_Input delan);
    std::vector<double> get_tau_delan();
    void Nograd();
    void DeLaN_DOB();

private:
    struct Impl;
    std::unique_ptr<Impl> pimpl_;
};


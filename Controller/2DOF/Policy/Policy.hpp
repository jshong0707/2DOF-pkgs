#pragma once

#include <iostream>
#include <cmath>
#include <memory>
#include <iostream>
#include <PolicyInput.hpp>
#include <vector>

class Policy
{

public:
    Policy();
    ~Policy();
    void policy_inference();
    void get_policy_input(Policy_Input policy);
    Policy_Output get_policy_output();

    // vector<double> get_policy_output();
    // void Nograd();
    // void DeLaN_DOB();

private:
    struct Impl;
    std::unique_ptr<Impl> pimpl_;
};

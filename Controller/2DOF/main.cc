/* General includes */
#include <stdio.h>
#include <stdlib.h>
#include <unistd.h> //C POSIX lib header. Header for accessing to the POSIX OS API
#include <fcntl.h> //C POSIX lib header. Header for opening and locking files and processing other tasks.
#include <signal.h> //Header for signal processing
#include <sys/timerfd.h> //
#include <string.h>
#include <malloc.h> //Memory allocation
#include <pthread.h> //Header for using Thread operation from xenomai pthread.h
#include <error.h> //
#include <errno.h> //Header for defining macros for reporting and retrieving error conditions using the symbol 'errno'
#include <sys/mman.h> //
// #include <rtdm/ipc.h> //
#include <inttypes.h> //
#include <iostream>   // std::cout, std::endl
#include <cstring>    // std::strerror
#include <memory>

/* x4 includes */
#include <evl/clock.h>
#include <evl/evl.h>
#include <evl/mutex.h>
#include <evl/syscall.h>
#include <evl/thread.h>
#include <evl/timer.h>

/* Personal includes */
//Have to write includes in CMakeLists.txt in order to fully
//include personal headers.
#include <data_mutex.hpp>
#include <ethercat.h>
#include <ecat_func.hpp>
#include "rt_func.hpp"
#include "intra_process_state_manager.hpp"
#include "inter_process_state_manager.hpp"
#include "process_shared_data.hpp"

#include "Controller.hpp"
#include "Actuator.hpp"
#include "Kinematics.hpp"
#include "Trajectory.hpp"
#include "filter.hpp"
#include "Integrate.hpp"
#include "dataLogging.hpp"
#include "Inference.hpp"
#include "InferenceInput.hpp"   // DeLaN_Input/Output(고정 크기, trivially copyable)
#include "LFdouble_buffer.hpp"  // ★ 락프리 더블버퍼 (EVL 불필요)
#include "NetworkController.hpp"
#include <ATen/Parallel.h>
#include "IMU_Sensor.hpp"

#include "Policy.hpp"
#include "PolicyInput.hpp"
//! Declare Variable for Control !//

//! Declare Shared Pointer !//

std::shared_ptr<rt_func> rt_func_;

auto Act_ = std::make_shared<Actuator>(NUMOFSLAVES);
auto Traj_ = std::make_shared<Trajectory>();
auto filter_ = std::make_shared<filter>();
auto Ctrl_ = std::make_shared<Controller>(filter_);
auto Kin_ = std::make_shared<Kinematics>(Act_ ,Traj_, filter_);
auto Inf_ = std::make_shared<Inference>();
auto Net_Ctrl_ = std::make_shared<NetworkController>();
auto IMU_ = std::make_shared<IMU_Sensor>(); // 포트/baud는 환경에 맞게
auto Policy_ = std::make_shared<Policy>();

auto I_ = std::make_shared<Integrate>(Act_, Traj_, Ctrl_, Kin_, Inf_, Net_Ctrl_, IMU_);

auto Logging_ = std::make_shared<dataLogging>();


//! Mutex Data !//
SharedData_thread d{};

//! Lock-Free DoubleBuffer (단방향 SPSC 2개)
LFDoubleBuffer<DeLaN_Input>  delan_input;   // RT -> Inference
LFDoubleBuffer<DeLaN_Output> delan_output;  // Inference -> RT
LFDoubleBuffer<Policy_Input>  policy_input;   // RT -> Inference
LFDoubleBuffer<Policy_Output> policy_output;  // Inference -> RT

using namespace std;

//personal
double motor_offset[NUMOFSLAVES];       
double position_refined[NUMOFSLAVES];   
double position_raw_calc[NUMOFSLAVES];  
//SEND                                  
int8_t modeOP[NUMOFSLAVES];             
uint16_t controlword[NUMOFSLAVES];      
double target_torque[NUMOFSLAVES];      
double target_speed[NUMOFSLAVES];       
double target_position[NUMOFSLAVES];    
uint32_t digital_output[NUMOFSLAVES];   
//RECEIVE                               
int32_t position_raw[NUMOFSLAVES];     
int32_t velocity_raw[NUMOFSLAVES];     
int16_t torque_raw[NUMOFSLAVES];       
int16_t Ain1_raw[NUMOFSLAVES];          
// uint32_t DCvolt_raw[NUMOFSLAVES];       
uint32_t Din_raw[NUMOFSLAVES];          
uint16_t statusword[NUMOFSLAVES];      
int8_t modeofOP_disp[NUMOFSLAVES];     
uint16_t slave_state[NUMOFSLAVES];

double vel_derivative_cutoff;
double accel_derivative_cutoff;

/******************************/
/******* Shared Memory ********/
/******************************/

InterProcessStateManager *shm_manager = nullptr;

/* Setup for RT thread */
#define RT_PERIOD_MS 1 // 1 msec 실시간 루프 주기
#define XDDP_PORT 0 // RT 파이프 포트 번호

pthread_t rt;
int sigRTthreadKill = 0;
//End of setup for RT thread

/* Definitions for SOEM */
const char *IFNAME = "enp1s0"; // "enx98fc84ec7fcc" "enp1s0"
char IOmap[4096]; //
int expectedWKC; //Working Counter:
volatile int wkc; //Doesn't want to occupy memory location

/* Definitions for CiA402 (DS402?) */
double CL[NUMOFSLAVES]; //Current Limit(CL) in ELMO driver, in Amp

// Thread work functions
auto main_thread = [](double sampling_ms, unsigned long long overrun_count){
    static int tick=0;
    
    // DLN 출력 최신값 유지용
    static DeLaN_Output last_out{}; 
    static Vector2d last_action{};
    static Policy_Output last_policy_out{};

    if(!sigRTthreadKill) //perform the task untill the kill signal is reached
    {
        ec_send_processdata(); //PDO sending
        Act_->Receive_DATA();


        //!User codes for RT task (Control algorithms)
        I_->get_GUI_flags(); // Get GUI Flags (ctrl_on, traj_on, taskspace_dob_on, taskspace_admittance_on)
        I_->mode_update();   // Trajectory Mode Update
        I_->Cal_state(vel_derivative_cutoff, accel_derivative_cutoff); // Time update, Kinematics, Model Parameter Calculation

        I_->get_traj();      // Trajectory Update



            //! LF Double Buffer
                {
                    auto* wb = policy_input.begin_write();

                    // 1) joint q, dq (parallel 그대로)
                    const auto q    = Kin_->get_q_bi();
                    const auto qdot = Kin_->get_qdot_bi_tustin();

                    for (int i = 0; i < DOF; ++i) {
                        wb->q[i] = q[i];
                        wb->dq[i] = qdot[i];
                        wb->last_action[i] = last_action[i]; // (주의) last_action 의미가 학습과 일치해야 함
                    }

                    // 2) base dz, ddz (world)
                    wb->base_dz_w  = I_->get_base_dz_w();
                    wb->base_ddz_w = I_->get_base_ddz_w();   // ✅ I_에 이 함수가 있어야 함(없으면 아래 참고)

                    // 3) contact flag (bool)
                    wb->contact_flag = true; //I_->get_in_contact(); // ✅ bool 반환 함수로 맞추기(없으면 아래 참고)

                    policy_input.publish();
                }

                //? Policy output (Policy thread -> RT)
                {
                    Policy_Output out;
                    if (policy_output.read(out)) {
                        last_policy_out = out;
                        last_action[0] = out.action[0];
                        last_action[1] = out.action[1];
                    }

                    I_->get_traj_policy(last_policy_out);
                }

        //! LF Double Buffer
            //? DeLaN
            {
                auto* wb = delan_input.begin_write();
                for(int i = 0; i < DOF; i++)
                {
                    wb->q[i]   = Kin_->get_q_bi()[i];
                    wb->dq[i]  = Kin_->get_qdot_bi_tustin()[i];
                    wb->ddq[i] = Kin_->get_qddot_bi_tustin()[i];
                }
                delan_input.publish();
            }

            //! LF Double Buffer
            //? DeLaN
            {
                DeLaN_Output out;
                if (delan_output.read(out)) {
                    last_out = out;
                }

                Net_Ctrl_->get_tau_delan(last_out.tau);

                // Net_Ctrl_->get_tau_delan(last_out.tau);

                // Vector2d A;
                // A << 1, 1;
                // Net_Ctrl_->DeLaN_DOB(A); 

                // cout << Net_Ctrl_->get_dhat()[0] << "   " << Net_Ctrl_->get_dhat()[1] << endl;
                // cout << last_out.tau[0] << ", " << last_out.tau[1] << endl;
            }


        for(int i = 0; i < NUMOFSLAVES; i++ )
            target_torque[i] = 0;
        

        I_->Ctrl();

        // (기존) 내부 토크 사용
        for(int i = 0; i< NUMOFSLAVES; i++)
            target_torque[i] = I_->get_tau_bi_input()[i];

        //! Multi Processing (GUI shared mem) - 기존 유지
        {
            auto& shm = InterProcessStateManager::getInstance(); // 이미 생성된 싱글턴
            auto acc = shm.getSafeAccess();                      // lock 자동

        //! Send to GUI
            acc->control = I_->data();
        //! Send Actuator Data
            acc->actuator = Act_->data();

        //! Get from GUI
            if(acc->gui_cmd.motor_offset_on)
            {
                Act_->resetMotorOffset();
                Logging_->save_motor_offset();
                Act_->read_motor_offset();
            }

            vel_derivative_cutoff = acc->gui_cmd.vel_derivative_cutoff[0];
            accel_derivative_cutoff = acc->gui_cmd.accel_derivative_cutoff[0];
            
            for(int i = 0; i < NUMOFSLAVES; i++)
            {
                //* Control Word *//
                d.controlword[i] = acc->gui_cmd.controlword[i];
            }

            acc->b_system_ready = true;
        } // unlock 자동

        //Try to get mutex to sync data with GUI thread (기존 유지)
        if(!pthread_mutex_trylock(&d.data_mut)) //trylock: Doesn't wait lock.
        {
            d.sampling_time_ms = sampling_ms; //when the thread get the mutex, write data into shared global variables
            d.overrun_cnt = overrun_count;

            d.ecat_wkc = wkc;
            d.ecat_expected_wkc = expectedWKC;

            d.ecat_states[0] = slave_state[0]; //
            for (int i=0;i<NUMOFSLAVES;i++)
            {
                // d.motor_position[i]            = position_refined[i];
                // d.motor_position_raw_calc[i]   = position_raw_calc[i];
                
                
                d.motor_torque[i]              = ((double)torque_raw[i]) * (20.0 / 1000.0);
                d.statusword[i]                = statusword[i];
                d.mode_disp[i] = modeofOP_disp[i];
                d.ecat_states[i+1] = slave_state[i+1]; //Since 0:Master

                modeOP[i]           = 10;
                controlword[i]      = d.controlword[i];
                motor_offset[i]     = d.motor_offset[i];
                d.target_torque[i]  = target_torque[i];
            }

            pthread_mutex_unlock(&d.data_mut); //after writing data, unlock mutex ASAP
        }



        Act_->Send_DATA();
        Logging_->save_data_leg(I_, Logging_->getFid());
        
    }
};

auto pinocchio_thread = [](double sampling_ms, unsigned long long overrun_count){
  static int tick=0;
  //   std::cout << "[B] tick " << tick++ << std::endl;
};

auto policy_thread = [](double sampling_ms, unsigned long long overrun_count){
    static Policy_Input in_last{};
    using clock = std::chrono::steady_clock;

    static auto last_loop_time  = clock::now();
    static auto last_print_time = clock::now();
    static auto last_policy_dt_print = clock::now();

    // (옵션) 실제 콜백 주기 확인용
    const auto loop_start = clock::now();
    const double dt_ms =
        std::chrono::duration_cast<std::chrono::duration<double, std::milli>>(loop_start - last_loop_time)
            .count();
    last_loop_time = loop_start;


    // ===== 1) RT -> Policy 입력 최신값 갱신 =====
    Policy_Input in;
    if (policy_input.read(in)) {
        in_last = in;
    }

    // ===== 2) inference =====
    Policy_->get_policy_input(in_last);
    Policy_->policy_inference();
    const auto act = Policy_->get_policy_output();

    // ===== 3) Policy -> RT publish =====
    auto* ob = policy_output.begin_write();
    for (int i = 0; i < DOF; ++i)
        ob->action[i] = act.action[i];
    policy_output.publish();

    // ===== 4) 1초마다 디버그 출력 (새 obs 기준) =====
    const auto now = clock::now();
    if (std::chrono::duration_cast<std::chrono::seconds>(now - last_print_time).count() >= 1) {
        last_print_time = now;

        std::printf("[Policy Loop] nominal_ms=%.3f  dt_ms=%.3f  overrun=%llu\n",
                    sampling_ms, dt_ms, overrun_count);

        // ---- INPUT ----
        std::printf("[Policy Input]\n");

        std::printf("  q        : ");
        for (int i = 0; i < DOF; ++i) std::printf("%+.4f ", in_last.q[i]);
        std::printf("\n");

        std::printf("  dq       : ");
        for (int i = 0; i < DOF; ++i) std::printf("%+.4f ", in_last.dq[i]);
        std::printf("\n");

        std::printf("  base_dz_w  : %+.4f\n", in_last.base_dz_w);
        std::printf("  base_ddz_w : %+.4f\n", in_last.base_ddz_w);
        std::printf("  contact    : %d\n", (in_last.contact_flag ? 1 : 0));

        std::printf("  last_act : ");
        for (int i = 0; i < DOF; ++i) std::printf("%+.4f ", in_last.last_action[i]);
        std::printf("\n");

        // ---- OUTPUT ----
        std::printf("[Policy Output]\n");
        std::printf("  act     : ");
        for (int i = 0; i < DOF; ++i) std::printf("%+.4f ", act.action[i]);
        std::printf("\n\n");
    }
};


void* threadInference(void*)
{
    // Xenomai 비RT 스케줄
    sched_param sch{};
    sch.sched_priority = 0;
    pthread_setschedparam(pthread_self(), SCHED_OTHER, &sch); // 실패해도 치명적은 아님

    //! LibTorch 오퍼레이터 내부 병렬 스레드 수(intra-op) 설정
    // at::set_num_threads(1);
    // at::set_num_interop_threads(1);

    DeLaN_Input in_last{};

    // 메인 추론 루프
    while (!sigRTthreadKill) {
        // 1) RT → Inference 입력 (무락) : 최신 스냅샷만 사용
        DeLaN_Input in;
        if (delan_input.read(in)) {
            in_last = in;
        }
        Inf_->get_delan_input(in_last);

        //! Inferece
            Inf_->DeLaN_Inference();

        //! Inference → RT Publish(Unlock)
            auto* ob = delan_output.begin_write();
            const auto tau = Inf_->get_tau_delan(); // std::vector<double>
            
        for (int i = 0; i < DOF; ++i) ob->tau[i] = tau[i];
        delan_output.publish();

    }
    return nullptr;
}


void* threadPolicy(void*)
{
    at::set_num_threads(1);
    at::set_num_interop_threads(1);
    rt_func_->run_periodic(3, 5, 70, policy_thread);
    return nullptr;
}

// Thread entry wrappers
void *rt_Thread(void *) 
{
    // SOEM 초기화
    if (!soem_init()) {
        std::cerr << "SOEM init failed\n";
        return nullptr;
    }
    if (!Act_->BindPDO()) {
        std::cerr << "BindPDO failed for Actuator\n";
        return nullptr;
    } else {
        std::cerr << "Binding is done successfully!\n";
    }

    rt_func_->run_periodic(0, 1, 90, main_thread); // cpu num, sampling time, RT priority(높으면 더 우선)
    return nullptr;  
}
void *threadB(void *) { rt_func_->run_periodic(1, 2, 80, pinocchio_thread); return nullptr; }
// void *threadC(void *) 
// { rt_func_->run_periodic(2, 3, 70, logging_thread); return nullptr; }
void *threadC(void *) 
{ return threadInference(nullptr); }

/* Main Function */
int main(int argc, char *argv[])
{
    if (!rt_func_) {
        rt_func_ = std::make_shared<rt_func>();
    }

    // RxPDO 초기화
    d.motor_torque.fill(0.0);
    d.statusword.fill(0.0);
    //TxPDO
    d.controlword.fill(0.0);
    d.target_torque.fill(0.0);    
    d.ecat_states.fill(0.0);
    d.motor_offset.fill(0.0);
    d.motor_position_raw_calc.fill(0.0);

    if (I_->init_sensors()) {
        std::cerr << "Sensor initialization failed !!\n";
        return 1;
    }

    //! Create and init Shared Memory 
        auto& shm = InterProcessStateManager::getInstance(/*creator=*/true); // 생성자 프로세스
        {
            auto acc = shm.getSafeAccess(); // lock 자동
            cout << "System is ready" << endl;
            acc->b_system_ready = true;
        } // unlock 자동
            

    //! Create Thread  
        constexpr int NUM_THREADS = 4;
        pthread_t threads[NUM_THREADS];

        // create threads with distinct functions and pin to cores
        pthread_create(&threads[0], nullptr, rt_Thread, nullptr);
        rt_func_->pin_to_cpu(threads[0], 0);  
        pthread_create(&threads[1], nullptr, threadB, nullptr);
        rt_func_->pin_to_cpu(threads[1], 1);
        pthread_create(&threads[2], nullptr, threadInference, nullptr);
        rt_func_->pin_to_cpu(threads[2], 2);
        pthread_create(&threads[3], nullptr, threadPolicy, nullptr);
        rt_func_->pin_to_cpu(threads[3], 3);

        // rt_func_->pin_to_cpus(threads[2], {2, 3, 4, 5});

        // Thread 종료
        for (int i = 0; i < NUM_THREADS; ++i) {
            pthread_join(threads[i], nullptr);
        }

    return 0;
}

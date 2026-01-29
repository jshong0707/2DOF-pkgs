#include "Actuator.hpp"
#include "ecat_func.hpp"
#include <ethercat.h>
#include <cmath>
#include "inter_process_state_manager.hpp"
#include "filter.hpp"
#include "fstream"

//* Somanet은 gear비가 고려된 load torque를 입력으로 받고, 또 출력함
//* Peak Current = 27.5848A, Peak Torque = 60Nm
struct Actuator::Impl{

    std::unique_ptr<filter> F; 

    int numofslaves;
    double torque_constant = 0.241679;
    double GearRatio = 9.0;
    double controlword[NUMOFSLAVES];

    // Circulo 9 (SOMANET) 구조체 포인터 정의
    std::vector<output_SOMANET_t*> out_somanet;  // RxPDO (우리가 슬레이브로 보내는 데이터)
    std::vector<input_SOMANET_t*>  in_somanet;    // TxPDO (슬레이브로부터 받는 데이터)
    const char* motor_offset_path = "../data/motor_offset/motor_offset.csv";
    
    //! Loaded Motor Offset
        std::vector<double> loaded_motor_offset;

    Actuator_DATA a;
    // GUI_Command gui_cmd;
    
    int sigRTthreadKill = 0;
    uint16_t slave_state[NUMOFSLAVES];
    
    
    Impl(int n) 
    : numofslaves(n),
    out_somanet(n, nullptr), in_somanet(n, nullptr), F(std::make_unique<filter>())
    {
        loaded_motor_offset.resize(NUMOFSLAVES);
        read_motor_offset();
    }
    
    bool BindPDO() {
        // SOEM 슬레이브 인덱스는 1..ec_slavecount
        if (numofslaves < 1 || numofslaves > ec_slavecount) return false;

        // Set pointer size
        in_somanet.resize(numofslaves, nullptr);
        out_somanet.resize(numofslaves, nullptr);

        a.numofslaves = static_cast<uint32_t>(numofslaves);

        for (int i = 0; i < numofslaves; ++i) {
            int si = i + 1; // 1-based → 0-based 매핑
            in_somanet[i]  = reinterpret_cast<input_SOMANET_t*>(ec_slave[si].inputs);
            out_somanet[i] = reinterpret_cast<output_SOMANET_t*>(ec_slave[si].outputs);
            if (!in_somanet[i] || !out_somanet[i]) {
                std::fprintf(stderr, "BindPDO: null PDO at slave %d (in=%p, out=%p)\n",
                             si, (void*)in_somanet[i], (void*)out_somanet[i]);
                return false;
            }
        }
        return true;
    }

    void Receive_DATA()
    {
        wkc = ec_receive_processdata(EC_TIMEOUTRET); //returns WKC

        if(!sigRTthreadKill) //perform the task untill the kill signal is reached
        {
            // ec_send_processdata(); //PDO sending
            // wkc = ec_receive_processdata(EC_TIMEOUTRET); //returns WKC

             for (int i = 1; i <= numofslaves; i++)
                slave_state[i] = ec_slave[i].state;
            

            if(expectedWKC>wkc)
            {
                sigRTthreadKill = 1; //Kill the entire of the RT thread
            }


        for (int i = 0; i < numofslaves; ++i) {
            auto* in = in_somanet[i];           // in_somanet이 vector/배열이어야 함
            if (!in) continue;

            // 값 채우기 (벡터 크기는 BindPDO에서 numofslaves로 resize 되어 있어야 함)
            a.pos_raw[i]       = static_cast<double>(in->position_actual_value);
            a.vel_raw[i]       = static_cast<double>(in->velocity_actual_value);
            a.torque_raw[i]    = static_cast<double>(in->torque_actual_value);
            a.statusword[i]    = in->statusword;                   // uint16_t 벡터
            a.modeofOP_disp[i] = in->mode_of_operation_display;    // int8_t 벡터

            
            a.position_raw_calc[i]   = ((double)a.pos_raw[i]) * (2*M_PI / 1048576.0 / 9.0);
            // a.position_refined[i] = a.position_raw_calc[i]-a.motor_offset[i];
        
            if(i == 0) //HIP MOTOR -> +++ RR 기준
            {
                a.position_refined[i] = +(a.position_raw_calc[i]-loaded_motor_offset[i]);
                a.actuator_torque[i] = +a.torque_raw[i] * (20.0/1000.0); // Gear 비를 거친 load단의 토크
                a.current[i] = +a.torque_raw[i] * (20.0/1000.0) / (torque_constant * GearRatio);

            }
            else //KNEE MOTOR -> --- RR 기준
            {
                a.position_refined[i] = -(a.position_raw_calc[i]-loaded_motor_offset[i]);
                a.actuator_torque[i] = -a.torque_raw[i] * (20.0/1000.0); // Gear 비를 거친 load단의 토크
                a.current[i] = -a.torque_raw[i] * (20.0/1000.0) / (torque_constant * GearRatio);
            }
            
            a.joint_angle[i] = a.position_refined[i];
            
        }

        // //HIP MOTOR
        // a.joint_angle[0] =  - a.position_refined[0] + M_PI/4;
        // //KNEE MOTOR
        // a.joint_angle[1] = a.position_refined[1] + M_PI*3/4;

        // //HIP MOTOR
        // a.joint_angle[0] =  a.position_refined[0] - M_PI*7/12;
        // //KNEE MOTOR
        // a.joint_angle[1] = a.position_refined[1] + M_PI*7/18;

        //HIP MOTOR New (시작 몸통 높이: 70cm)
        a.joint_angle[0] = a.position_refined[0] - 1.906315;
        //KNEE MOTOR Old (시작 몸통 높이: 70cm)
        a.joint_angle[1] = a.position_refined[1] + 0.875748;


        }
    
    }

    void Send_DATA()
    {
        //* GUI command from Shared Memory *//
            {
            auto& shm = InterProcessStateManager::getInstance(); // 이미 생성된 싱글턴
            auto acc = shm.getSafeAccess();                      // lock 자동
            
                for(int i = 0; i < NUMOFSLAVES; i++)
                {
                    controlword[i] = acc->gui_cmd.controlword[i];
                }
            } 

        //! Safety

        for(int i=0;i<NUMOFSLAVES;i++)
        {
            if(d.target_torque[i] > 30 || d.target_torque[i] < -30 )
            {
                if(controlword[i] = 128)
                    std::cout << i << " Motor torque is out of range" << std::endl;
                
                d.target_torque[i] = 0;
                controlword[i] = 0;
            }

            if(i == 1) // KNEE MOTOR -> - RR 기준
            {
                out_somanet[i]->target_torque   = (-d.target_torque[i]) * (1000.0 / 20.0); //단위: 정격토크/1000 ex) 1000 -> 정격토크
            }
            else // HIP MOTOR -> + RR 기준
            {
                out_somanet[i]->target_torque   = (+d.target_torque[i]) * (1000.0 / 20.0);
            }
            
            out_somanet[i]->mode_of_operation = 10;
            out_somanet[i]->controlword     = controlword[i];
            
            
        }

        // std::cout << "Ctrl input: " << -d.target_torque[0] << "  " <<  -d.target_torque[1] << std::endl;
    }




    void resetMotorOffset() {
        for (int i = 0; i < numofslaves; ++i) {
            // a.motor_offset을 현재 측정된 raw 각도 값으로 지정
            a.motor_offset[i] = a.position_raw_calc[i];
        }
    }

    void read_motor_offset(){
        
        std::ifstream f(motor_offset_path);
        if (!f.is_open()) {
            std::perror("Failed to open motor_offset.csv");
            return;
        }

        std::string line, last;
        while (std::getline(f, line)) {
            if (!line.empty()) last = line; // 마지막 줄 저장
        }
        f.close();

        std::stringstream ss(last);
        std::string value;
        int i = 0;
        while (std::getline(ss, value, ',') && i < NUMOFSLAVES) {
            try {
                loaded_motor_offset[i] = std::stod(value);
            } catch (...) {

            }
            ++i;
        }

        std::cout << "[Actuator] Loaded motor offset: ";
        for (auto v : loaded_motor_offset) std::cout << v << " ";
        std::cout << std::endl;

        
    }

    

};


Actuator::Actuator(int n)
    :pimpl_(std::make_unique<Impl>(n))
{

}

Actuator::~Actuator() = default;

void Actuator::Receive_DATA()
{
    pimpl_->Receive_DATA();
    // std::cout << pimpl_->numofslaves << "   " << pimpl_->pos_load[0] << "  " << pimpl_->pos_load[1] << std::endl;
}
void Actuator::Send_DATA()
{
    pimpl_->Send_DATA();
}

double Actuator::get_joint_angle(int num){return pimpl_->a.joint_angle[num];}
double Actuator::get_actuator_torque(int num){return pimpl_->a.actuator_torque[num];}
    

bool Actuator::BindPDO() { return pimpl_->BindPDO(); }

const Actuator_DATA& Actuator::data() const {return pimpl_->a;}



void Actuator::resetMotorOffset() {
    pimpl_->resetMotorOffset();
}

int Actuator::get_numofjoints(){
    return pimpl_->numofslaves;
}

double Actuator::get_motor_offset(int num){return pimpl_->a.motor_offset[num];}
// void Actuator::read_motor_offset(std::vector<double>& motor_offset_from_csv){
//     pimpl_->read_motor_offset(motor_offset_from_csv);
// }
void Actuator::read_motor_offset(){
    pimpl_->read_motor_offset();
}

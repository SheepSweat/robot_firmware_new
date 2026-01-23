/*
 * arm_control_task.h
 *
 *  Created on: Feb 3, 2025
 *      Author: 15983
 */

#ifndef TASKS_INC_ARM_CONTROL_TASK_H_
#define TASKS_INC_ARM_CONTROL_TASK_H_

#include "typedefs.h"

//if defined, remote mode will not execute 2d kinematics calculation
//#define KEYBOARD_ONLY


#define DAMIAO_JOINT_SIZE 7
#define DAMIAO_CAN_CHANNEL hcan2
#define POS_MODE_OFFSET 0x100

#define JOINT_LENGTH 370

//Transmission IDs
#define j1_TXID  0x007
#define j2_TXID  0x001
#define j3_TXID  0x003
#define j4_TXID  0x004
#define j5_TXID  0x005
#define j6_TXID  0x006
#define j7_TXID  0x007

//Receiving IDs
#define j1_RXID  0x060
#define j2_RXID  0x000
#define j3_RXID  0x020
#define j4_RXID  0x030
#define j5_RXID  0x040
#define j6_RXID  0x050


#define MIN_JOINT_SPEED 0.5

#define FSM_TOLERANCE 5.0f
#define ABS_MIN_TOLERANCE 0.05


//Initialise the CAN bus data variables
extern CAN_TxHeaderTypeDef TxHeader;
extern CAN_RxHeaderTypeDef RxHeader;

extern uint32_t TxMailbox;
extern uint8_t TxData[8];
extern uint8_t RxData[8];

typedef enum{
	ARM_RESTING,
	ARM_SELF_CHECK,
	ARM_READY,
	ARM_DISABLING,
	CUBE_PICKING
} arm_state;

typedef enum{
	IDLING,
	EXTENDING,
	PICKING,
	PICKED_UP
} cube_picking_state;

typedef struct{
	float kp;
	float ki;
	float kd;
}damiao_vel_pid_data;

extern int check;


typedef struct
{
	uint8_t id;
	uint8_t error;
	float target_angle;
	float last_angle;
	float position;
	float velocity;
	float torque;
	uint8_t T_MOS;
	uint8_t T_rotor;
	uint32_t time[2];
	float predicted_angle;
} Damiao;


extern Damiao joints[DAMIAO_JOINT_SIZE];
extern float rc_arm_pos[2];	//[0] = x_poos, [1] = y_pos
extern damiao_vel_pid_data arm_vel_pid[DAMIAO_JOINT_SIZE];
extern float custom_controller_offset[DAMIAO_JOINT_SIZE][3];
extern float joint_offset[DAMIAO_JOINT_SIZE][2];
extern int8_t joint_reverse[DAMIAO_JOINT_SIZE];
extern cube_picking_state cube_pick_state;
extern arm_state arm_st;

void initialiseDamiaoMotor(int ID);
void disableDamiaoMotor(int ID);
float uint_to_float(int x_int, float x_min, float x_max, int bits);
int float_to_uint(float x, float x_min, float x_max, int bits);

float map_motor_pos(float controller_angle, float controller_min, float controller_max,
							float joint_min, float joint_max, int8_t reverse);


void ctrl_motor(CAN_HandleTypeDef hcan,uint16_t id, float _pos, float _vel, float _KP, float _KD, float _torq);
void ctrl_damiao_motor_pos_vel(CAN_HandleTypeDef hcan, uint16_t motor_id, float pos, float vel);

void initialiseDamiaoMotors();

void cube_storage(uint16_t mode_lr);
void calculate_2d_kinematics(int J5State, float x_pos, float y_pos);

void damiao_overheat_alert(Damiao* joint);

void arm_control_task(void* arg);

void control_arm();



#endif /* TASKS_INC_ARM_CONTROL_TASK_H_ */

/*
 * arm_control.c
 *
 *  Created on: Jan 23, 2025
 *      Author: 15983
 */

#include "board_lib.h"
#include "bsp_damiao.h"
#include "arm_control_task.h"
#include "motor_control.h"
#include "master_task.h"
#include "control_input_task.h"
#include "buzzing_task.h"
#include <math.h>

#define check_range(t, min, max) ((t) > (min) && (t) < (max))
#define ENABLED_YAW 0
#define DISABLED_YAW 1

//#define FSM_TESTING


CAN_TxHeaderTypeDef TxHeader;
CAN_RxHeaderTypeDef RxHeader;
uint32_t TxMailbox;
uint8_t TxData[8];
uint8_t RxData[8];

Damiao joints[DAMIAO_JOINT_SIZE];
static int motor_TX_ID[DAMIAO_JOINT_SIZE] = {j1_TXID, j2_TXID, j3_TXID, j4_TXID, j5_TXID, j6_TXID, j7_TXID};
float rc_arm_pos[2] = {500, 500};	//[0] = x_poos, [1] = y_pos

int8_t joint_reverse[DAMIAO_JOINT_SIZE] = {1, 1, -1, 1, 1, 1, 1};	//for taking in inputs at can_msg_processor.c

static uint8_t yaw_mode = DISABLED_YAW;


damiao_vel_pid_data arm_vel_pid[DAMIAO_JOINT_SIZE] = {{3, 0, 0}, {1, 0, 0}, {1, 0, 0},
		{30, 0, 0}, {15, 0, 0}, {15, 0, 0}, {1, 0, 0}};

//min, max, resting pos for the controller
float custom_controller_offset[DAMIAO_JOINT_SIZE][3] = {{-40, 220, 90}, {46, 237, 47}, {105, 200, 190},
									{0, 300, 145}, {0, 143, 143}, {0, 300, 145}, {0, 0, 0}};
//min, max, position, in degree
float joint_offset[DAMIAO_JOINT_SIZE][2] = {{-2.8, 2.9}, {-1.80, 1.57}, {-1.2, 0.74}, {-2, 2}, {-1.58, 1.58}, {-2, 2}, {-1, 1}};

float joint_ready_pos[DAMIAO_JOINT_SIZE] = {0, -1.0, -0.9, 0, 0, 0, 0};
float joint_resting_pos[DAMIAO_JOINT_SIZE] = {0, -1.7, -1.2, 0, 0, 0, 0};
static float joint_min_speed[DAMIAO_JOINT_SIZE] = {0.5, 0.5, 0.5, 1, 1, 1, 1};
static float cube_picking_fsm[3][DAMIAO_JOINT_SIZE] = 	{	{0, 0.07382, 0.20001, 0, 1.53792, 0, 0},
														{0, 0.63535, -0.40150, 0, 0.42020, 0, 0},
														{0, 0.33474, 0.47742, 0, -1.56386, -1.27479, 0} };


//for fsm
#ifdef FSM_TESTING
arm_state arm_st = ARM_SELF_CHECK;
#else
arm_state arm_st = ARM_RESTING;
#endif
cube_picking_state cube_pick_state = IDLING;

static uint8_t last_remote_mode = SW_SHUTDOWN;





float map_motor_pos(float controller_angle, float controller_min, float controller_max,
							float joint_min, float joint_max, int8_t reverse){

	if (controller_angle < controller_min) controller_angle = controller_min;
	if (controller_angle > controller_max) controller_angle = controller_max;	//very sus constrain

	float normalised = (controller_angle - controller_min)/(controller_max - controller_min);	//0 to 1
	normalised = reverse == 1 ? normalised : 1 - normalised;
	return (normalised) * (joint_max - joint_min) + joint_min;
}

uint8_t is_joint_near_position(float joint_position, float target_position, float alpha_percent) {
    float tolerance = (alpha_percent / 100.0f) * fabs(target_position) + ABS_MIN_TOLERANCE;
    return (fabs(joint_position - target_position) <= tolerance) ? 1 : 0;
}

uint8_t state_transition_check(float target_pos[], uint8_t* state_variable, int state){
	uint8_t all_ready = 1;
	for (int i = yaw_mode; i < DAMIAO_JOINT_SIZE; i++) {
	    if (!is_joint_near_position(joints[i].position, target_pos[i], FSM_TOLERANCE)) {
	        all_ready = 0;
	        break;
	    }
	}
	if (all_ready) {
	    *state_variable = state;
	}
	return all_ready;
}

void control_damiao_fsm(float target_pos[], float target_time){
	for (int i = yaw_mode; i < DAMIAO_JOINT_SIZE; i++){
		float speed = fabs(target_pos[i] - joints[i].position) / target_time;
		ctrl_damiao_motor_pos_vel(DAMIAO_CAN_CHANNEL, motor_TX_ID[i], target_pos[i], speed);
		vTaskDelay(1);
	}
}

void initialiseDamiaoMotor(int ID)
{
	TxHeader.DLC = 8;  //The Data Bytes of the data. For the C620, it is 8 bytes of data.
	TxHeader.IDE = CAN_ID_STD;  //Standard CAN BUS transmission
	TxHeader.RTR = CAN_RTR_DATA; //RTR
	TxHeader.StdId = ID;		//The can bus signal

	TxData[0] = 0xFF;
	TxData[1] = 0xFF;
	TxData[2] = 0xFF;
	TxData[3] = 0xFF;
	TxData[4] = 0xFF;
	TxData[5] = 0xFF;
	TxData[6] = 0xFF;
	TxData[7] = 0xFC;
	HAL_CAN_AddTxMessage(&hcan1, &TxHeader, TxData, &TxMailbox);

	//setup pid for speed based on the pos
}

void initialiseDamiaoMotors(){

	for (uint8_t i = yaw_mode; i < (uint8_t)DAMIAO_JOINT_SIZE; i++){	//change back to i = 0 later
		initialiseDamiaoMotor(motor_TX_ID[i]);
		HAL_Delay(10);
	}
	//give success message
	int newBuzzCommand = ok;
	xQueueSend(g_buzzing_task_msg, &newBuzzCommand, (TickType_t)0);
}

void disableDamiaoMotors(){

	for (uint8_t i = yaw_mode; i < (uint8_t)DAMIAO_JOINT_SIZE; i++){
		disableDamiaoMotor(motor_TX_ID[i]);
		HAL_Delay(10);
	}

	int newBuzzCommand = not_ok;
	xQueueSend(g_buzzing_task_msg, &newBuzzCommand, (TickType_t)0);
}


void disableDamiaoMotor(int ID)
{
	TxHeader.DLC = 8;  //The Data Bytes of the data. For the C620, it is 8 bytes of data.
	TxHeader.IDE = CAN_ID_STD;  //Standard CAN BUS transmission
	TxHeader.RTR = CAN_RTR_DATA; //RTR
	TxHeader.StdId = ID;		//The can bus signal

	TxData[0] = 0xFF;
	TxData[1] = 0xFF;
	TxData[2] = 0xFF;
	TxData[3] = 0xFF;
	TxData[4] = 0xFF;
	TxData[5] = 0xFF;
	TxData[6] = 0xFF;
	TxData[7] = 0xFD;		//0xFC = 使能模式， 0xFD = 失能模式
	HAL_CAN_AddTxMessage(&hcan1, &TxHeader, TxData, &TxMailbox);
}

//MITControl function - Sourced from Damiao datasheet. Code was given
//kd must not be 0!
void ctrl_motor_mit(CAN_HandleTypeDef hcan, uint16_t id, float _pos, float _vel, float _KP, float _KD, float _torq) {
	uint16_t pos_tmp,vel_tmp,kp_tmp,kd_tmp,tor_tmp;
	pos_tmp = float_to_uint(_pos, P_MIN, P_MAX,16);
	vel_tmp = float_to_uint(_vel, V_MIN, V_MAX,12);
	kp_tmp = float_to_uint(_KP, KP_MIN, KP_MAX,12);
	kd_tmp = float_to_uint(_KD, KD_MIN, KD_MAX,12);
	tor_tmp = float_to_uint(_torq, T_MIN, T_MAX,12);

	TxHeader.StdId = id;
	TxHeader.IDE = CAN_ID_STD;
	TxHeader.RTR = CAN_RTR_DATA;
	TxHeader.DLC =0x08;
	TxData[0] = (pos_tmp >>8);
	TxData[1] = pos_tmp;
	TxData[2] = (vel_tmp >>4);
	TxData[3] = ((vel_tmp&0xF)<<4)|(kp_tmp>>8);
	TxData[4] = kp_tmp;
	TxData[5] = (kd_tmp >>4);
	TxData[6] = ((kd_tmp&0xF)<<4)|(tor_tmp>>8);
	TxData[7] = tor_tmp;

	HAL_CAN_AddTxMessage(&hcan, &TxHeader, TxData, &TxMailbox);
}

//function to control motor using position +velocity mode
//MOTOR ID OFFSET IS DONE IN THIS MODE, SO DO NOT ADD 0X100 ANYMORE
void ctrl_damiao_motor_pos_vel(CAN_HandleTypeDef hcan, uint16_t motor_id, float pos, float vel)
{
	uint8_t *pbuf, *vbuf;
	TxHeader.StdId = motor_id + POS_MODE_OFFSET;
	TxHeader.IDE = CAN_ID_STD;
	TxHeader.RTR = CAN_RTR_DATA;
	TxHeader.DLC =0x08;
	pbuf = (uint8_t*)&pos;
	vbuf = (uint8_t*)&vel;

	TxData[0] = *pbuf;
	TxData[1] = *(pbuf+1);
	TxData[2] = *(pbuf+2);
	TxData[3] = *(pbuf+3);

	TxData[4] = *vbuf;
	TxData[5] = *(vbuf+1);
	TxData[6] = *(vbuf+2);
	TxData[7] = *(vbuf+3);

	HAL_CAN_AddTxMessage(&hcan, &TxHeader, TxData, &TxMailbox);
}



void control_arm(){
	if (g_remote_cmd.sw == SW_ALL_ON || g_remote_cmd.sw == SW_GIMBAL){


		for (int i = yaw_mode; i < DAMIAO_JOINT_SIZE; i++){
			if (joints[i].target_angle != 0){

				float temp_vel = fabs(joints[i].target_angle - joints[i].position) * arm_vel_pid[i].kp;		//changed this for prediciton
				temp_vel = temp_vel < joint_min_speed[i] ? joint_min_speed[i] : temp_vel;
				ctrl_damiao_motor_pos_vel(DAMIAO_CAN_CHANNEL, motor_TX_ID[i], joints[i].target_angle,		//changed this
						temp_vel);
				vTaskDelay(1);
			}
		}
		vTaskDelay(1);
		//Compressor ID: center, right left
		//update_compressor_state(custom_controller_data.pumps_state[2],
			//	custom_controller_data.pumps_state[1], custom_controller_data.pumps_state[0]);
	}
}

void auto_cube_picking_fsm(){

	//update_compressor_state(custom_controller_data.pumps_state[2],
		//	custom_controller_data.pumps_state[1], custom_controller_data.pumps_state[0]);
	//state transition
	switch (cube_pick_state){
	case IDLING:
		if (arm_st == CUBE_PICKING){
			cube_pick_state = EXTENDING;
		}
		break;
	case EXTENDING:
		//condition to place the arm straight above the cube
		state_transition_check(cube_picking_fsm[0], &cube_pick_state, PICKING);
		break;
	case PICKING:
		state_transition_check(cube_picking_fsm[1], &cube_pick_state, PICKED_UP);
		break;
	case PICKED_UP:
		//condition to go back to extended mode, THEN
		if(state_transition_check(cube_picking_fsm[2], &cube_pick_state, IDLING)){
			//vTaskDelay(10);
#ifdef FSM_TESTING
			arm_st = ARM_SELF_CHECK;
#else
			arm_st = ARM_READY;
#endif
		}
		break;
	default:
		break;
	}

	//state action
	switch (cube_pick_state){
	case IDLING:
		break;
	case EXTENDING:
		//condition to place the arm straight above the cube
		control_damiao_fsm(cube_picking_fsm[0], 0.5f);
		break;
	case PICKING:
		control_damiao_fsm(cube_picking_fsm[1], 0.6f);
		break;
	case PICKED_UP:
		//condition to go back to extended mode
		control_damiao_fsm(cube_picking_fsm[2], 0.5f);
		break;
	}
}

void arm_fsm(){

	//state transition conditions
	switch (arm_st){
	case ARM_RESTING:
#ifdef KEYBOARD_ONLY
		if (g_remote_cmd.right_switch == ge_RSW_ALL_ON || g_remote_cmd.right_switch == ge_RSW_GIMBAL){
			if (control_mode == KEYBOARD_CTRL_MODE){
				arm_st = ARM_SELF_CHECK;
			}
		}
#else
		if (g_remote_cmd.sw == SW_ALL_ON || g_remote_cmd.sw == SW_GIMBAL){
			arm_st = ARM_SELF_CHECK;
		}
#endif
		break;
	case ARM_SELF_CHECK:
#ifdef FSM_TESTING
		state_transition_check(joint_ready_pos, &arm_st, CUBE_PICKING);
#else
		state_transition_check(joint_ready_pos, &arm_st, ARM_READY);
#endif
		break;
	case ARM_DISABLING:
		state_transition_check(joint_resting_pos, &arm_st, ARM_RESTING);
		break;
	default:
		break;
	}

	//reactions to each state
	switch (arm_st){
	case ARM_RESTING:
		//disableDamiaoMotors();
		break;
	case ARM_SELF_CHECK:
		control_damiao_fsm(joint_ready_pos, 0.5f);
		break;
	case ARM_READY:
		control_arm();
		break;
	case CUBE_PICKING:
		auto_cube_picking_fsm();
		break;


	case ARM_DISABLING:
		control_damiao_fsm(joint_resting_pos, 1.0f);
		break;
	default:
		break;
	}
}



void arm_control_task(void* arg){
	//some init functions
	vTaskDelay(10);

	while(1){
		if (joints[1].error == 0){
			initialiseDamiaoMotors();
		}
		if (g_remote_cmd.sw == SW_ALL_ON || g_remote_cmd.sw == SW_GIMBAL){
			if (last_remote_mode == SW_SHUTDOWN){
				initialiseDamiaoMotors();
			}
		}
		last_remote_mode = g_remote_cmd.sw;

		arm_fsm();
		vTaskDelay(1);
	}
}






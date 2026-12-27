#include "Robstride.h"
#include "string.h"
// RS01 CAN 2.0 manual 260713, sections 4.1.2 and 6.1/6.5.
// Override at build time only for firmware documented with a different span.
#ifndef ROBSTRIDE_PRIVATE_ANGLE_MAX
#define ROBSTRIDE_PRIVATE_ANGLE_MAX 12.566370614359172f  // 4*pi radians
#endif
#ifndef ROBSTRIDE_MIT_ANGLE_MAX
#define ROBSTRIDE_MIT_ANGLE_MAX 12.57f
#endif
#define P_MIN (-ROBSTRIDE_PRIVATE_ANGLE_MAX)
#define P_MAX ROBSTRIDE_PRIVATE_ANGLE_MAX
#define MIT_P_MIN (-ROBSTRIDE_MIT_ANGLE_MAX)
#define MIT_P_MAX ROBSTRIDE_MIT_ANGLE_MAX
 #define V_MIN -44.0f 
 #define V_MAX 44.0f
 #define KP_MIN 0.0f
 #define KP_MAX 500.0f
 #define KD_MIN 0.0f
 #define KD_MAX 5.0f
 #define T_MIN -17.0f
 #define T_MAX 17.0f

// Single foreground sender, with only the RX interrupt enabled on bxCAN.
// Waiting for TXOK prevents arbitration from reordering dependent commands.
static bool WaitForMailbox()
{
	for (int i = 0; HAL_CAN_GetTxMailboxesFreeLevel(&hcan) == 0; ++i) {
		if (i == 20) return false;
		HAL_Delay(1);
	}
	return true;
}

// Call after WaitForMailbox so that queue delays cannot consume a reply window.
static bool TransmitReady(CAN_TxHeaderTypeDef& header, uint8_t* data)
{
	uint32_t mailbox = 0;
	if (HAL_CAN_AddTxMessage(&hcan, &header, data, &mailbox) != HAL_OK) return false;
	for (int i = 0; HAL_CAN_IsTxMessagePending(&hcan, mailbox); ++i) {
		if (i == 20) {
			HAL_CAN_AbortTxRequest(&hcan, mailbox);
			return false;
		}
		HAL_Delay(1);
	}
	// A free mailbox can also indicate arbitration loss or a transmit error.
	const uint32_t flags = hcan.Instance->TSR;
	switch (mailbox) {
		case CAN_TX_MAILBOX0: return (flags & CAN_TSR_TXOK0) != 0;
		case CAN_TX_MAILBOX1: return (flags & CAN_TSR_TXOK1) != 0;
		case CAN_TX_MAILBOX2: return (flags & CAN_TSR_TXOK2) != 0;
		default: return false;
	}
}

static bool Transmit(CAN_TxHeaderTypeDef& header, uint8_t* data)
{
	return WaitForMailbox() && TransmitReady(header, data);
}

bool RobStride_Motor::WaitForState(uint32_t previous, int expected)
{
	for (int i = 0; i < 20 && status_count == previous; ++i) HAL_Delay(1);
	return status_count != previous && Pos_Info.pattern == expected && !error_code;
}

bool RobStride_Motor::StopAndConfirm()
{
	const uint32_t previous = status_count;
	return Disenable_Motor(0) && WaitForState(previous, 0);
}

bool RobStride_Motor::AbortCommand()
{
	// Best effort only. A bus fault may prevent even the stop frame.
	Disenable_Motor(0);
	return false;
}

bool RobStride_Motor::PrepareMode(uint8_t mode)
{
	if (MIT_Mode) return false;
	if (drw.run_mode.data == mode && Pos_Info.pattern == 2 && !error_code) return true;
	if (!StopAndConfirm() || !WriteAndConfirm(0x7005, mode, 0))
		return false;
	const uint32_t before_read = mode_read_count;
	if (!Get_RobStride_Motor_parameter(0x7005)) return false;
	for (int i = 0; i < 20 && mode_read_count == before_read; ++i) HAL_Delay(1);
	if (mode_read_count == before_read || drw.run_mode.data != mode || error_code)
		return false;
	const uint32_t before_enable = status_count;
	if (!Enable_Motor() || !WaitForState(before_enable, 2)) return AbortCommand();
	Motor_Set_All.set_motor_mode = mode;
	return true;
}

/*******************************************************************************
* @功能     		: RobStride电机实例化的构造函数
* @参数         : CAN ID
* @返回值 			: void
* @概述  				: 初始化电机ID。
*******************************************************************************/
RobStride_Motor::RobStride_Motor(uint8_t CAN_Id, bool MIT_mode)
{
	pending_mit_id = 0;
	mit_id_time = 0;
	have_mit_uid = false;
	CAN_ID = CAN_Id;	
	pending_private_id = 0;
	private_id_time = 0;
	private_uid_valid = false;
	Master_CAN_ID = 0xFD;	
	Motor_Set_All = Motor_Set();
	Pos_Info = Motor_Pos_RobStride_Info();
	error_code = 0;
	mode_read_count = 0;
	status_count = 0;
	drw.run_mode.data = -1;
	Motor_Set_All.set_motor_mode = move_control_mode;
	MIT_Mode = MIT_mode;
	MIT_Type = operationControl;
	mit_status_count = 0;
	mit_state = 0;
	mit_fault_pending = false;
	mit_query_in_flight = false;
	mit_query_time = 0;
	mit_fault_word = 0;
}
RobStride_Motor::RobStride_Motor(float (*Offset_MotoFunc)(float Motor_Tar) , uint8_t CAN_Id, bool MIT_mode)
{
	pending_mit_id = 0;
	mit_id_time = 0;
	have_mit_uid = false;
	CAN_ID = CAN_Id;	
	pending_private_id = 0;
	private_id_time = 0;
	private_uid_valid = false;
	Master_CAN_ID = 0xFD;	
	Motor_Set_All = Motor_Set();
	Pos_Info = Motor_Pos_RobStride_Info();
	error_code = 0;
	mode_read_count = 0;
	status_count = 0;
	drw.run_mode.data = -1;
	Motor_Set_All.set_motor_mode = move_control_mode;
	Motor_Offset_MotoFunc = Offset_MotoFunc;
	MIT_Mode = MIT_mode;
	MIT_Type = operationControl;
	mit_status_count = 0;
	mit_state = 0;
	mit_fault_pending = false;
	mit_query_in_flight = false;
	mit_query_time = 0;
	mit_fault_word = 0;
}
/*******************************************************************************
* @功能     		: uint16_t型转float型浮点数
* @参数1        : 需要转换的值
* @参数2        : x的最小值
* @参数3        : x的最大值
* @参数4        : 需要转换的进制数
* @返回值 			: 十进制的float型浮点数
* @概述  				: None
*******************************************************************************/
float uint16_to_float(uint16_t x,float x_min,float x_max,int bits){
    uint32_t span = (1 << bits) - 1;
		x &= span; 
    float offset = x_max - x_min;
    return offset * x / span + x_min;
}
/*******************************************************************************
* @功能     		: float浮点数转int型
* @参数1        : 需要转换的值
* @参数2        : x的最小值
* @参数3        : x的最大值
* @参数4        : 需要转换的进制数
* @返回值 			: 十进制的int型整数
* @概述  				: None
*******************************************************************************/
int float_to_uint(float x,float x_min,float x_max,int bits)
{
	float span = x_max - x_min;
	float offset = x_min;
	if(x > x_max) x = x_max;
	else if(x < x_min) x = x_min;
	return (int) ((x - offset)*((float)((1<<bits)-1))/span);
}
/*******************************************************************************
* @功能     		: uint8_t数组转float浮点数
* @参数        	: 需要转换的数组
* @返回值 			: 十进制的float型浮点数
* @概述  				: None
*******************************************************************************/
float Byte_to_float(uint8_t* bytedata)  
{  
	// The STM32 and RS01 both use little-endian 32-bit floats.
	float value;
	memcpy(&value, bytedata + 4, sizeof(value));
	return value;
}  
/*******************************************************************************
* @功能     	: MIT错位码 转换至 私有模式错位码
* @参数        	: MIT错位码
* @返回值 		: uint8_t
* @概述  		: None
*******************************************************************************/
uint8_t mapFaults(uint16_t fault16) {
    uint8_t fault8 = 0;

    if (fault16 & (1 << 14)) fault8 |= (1 << 4); // 过载故障
    if (fault16 & (1 << 7))  fault8 |= (1 << 5); // 未标定
    // Fault bit 3 is overvoltage. Keep it in the full word, not the encoder flag.
    if (fault16 & (1 << 2))  fault8 |= (1 << 0); // 欠压故障
    if (fault16 & ((1 << 1) | (1 << 4) | (1 << 5))) fault8 |= (1 << 1);
    if (fault16 & (1 << 0))  fault8 |= (1 << 2); // 过温

    return fault8;
}
void RobStride_Motor::ReceiveFrame(uint8_t* data, uint32_t id, uint32_t ide, uint32_t rtr, uint32_t dlc)
{
	if (!data || dlc != 8 || rtr != CAN_RTR_DATA) return;
	if (ide != (MIT_Mode ? CAN_ID_STD : CAN_ID_EXT)) return;
	RobStride_Motor_Analysis(data, id);
}

/*******************************************************************************
* @功能     	: 接收处理函数		（通信类型2 17应答帧 0应答帧）
* @参数1        : 接收到的数据
* @参数2        : 接收到的CANID
* @返回值 		: None
* @概述  		: drw只有通过通信17发送以后才有值
*******************************************************************************/
void RobStride_Motor::RobStride_Motor_Analysis(uint8_t *DataFrame,uint32_t ID_ExtId)
{
	if(MIT_Mode)
	{
		if (ID_ExtId == Master_CAN_ID)
		{
			if (DataFrame[0] != CAN_ID) return;
			// Status and fault responses share one ID. Serialize MIT queries on this motor.
			if (mit_fault_pending && (mit_query_in_flight || uint32_t(HAL_GetTick() - mit_query_time) < 20U) &&
				DataFrame[5] == 0 && DataFrame[6] == 0 && DataFrame[7] == 0)
			{
				mit_fault_pending = false;
				mit_fault_word = uint32_t(DataFrame[1]) | (uint32_t(DataFrame[2]) << 8) |
					(uint32_t(DataFrame[3]) << 16) | (uint32_t(DataFrame[4]) << 24);
				error_code = mapFaults(uint16_t(mit_fault_word));
				if (mit_fault_word & (1UL << 16)) error_code |= (1U << 1);
			}
			else
			{
				mit_state = DataFrame[6] & 0xE0;
				++mit_status_count;
				Pos_Info.Angle =  uint16_to_float((DataFrame[1]<<8) | (DataFrame[2]),MIT_P_MIN,MIT_P_MAX,16);
				Pos_Info.Speed =  uint16_to_float((DataFrame[3]<<4) | (DataFrame[4]>>4),V_MIN,V_MAX,12);
				Pos_Info.Torque = uint16_to_float((DataFrame[4]<<8) | (DataFrame[5]),T_MIN,T_MAX,12);
				Pos_Info.pattern = DataFrame[6] >> 6;
				Pos_Info.mit_fault = (DataFrame[6] & 0x20) != 0;
				Pos_Info.mit_warning = (DataFrame[6] & 0x10) != 0;
				Pos_Info.Temp = (((DataFrame[6] & 0x0F) << 8) | DataFrame[7]) * 0.1f;
			}
		}
		else if (ID_ExtId == CAN_ID || (pending_mit_id && ID_ExtId == pending_mit_id &&
			uint32_t(HAL_GetTick() - mit_id_time) < 50U))
		{
			uint64_t uid;
			memcpy(&uid, DataFrame, sizeof(uid));
			if (have_mit_uid && uid != Unique_ID) return;
			Unique_ID = uid;
			have_mit_uid = true;
			if (ID_ExtId == pending_mit_id) {
				CAN_ID = pending_mit_id;
				pending_mit_id = 0;
			}
		}
	}
	else 
	{
		// Type 0 uses the new address immediately. Match both the pending ID and UID.
		if ((ID_ExtId & 0x1FFF00FFUL) == 0xFE) {
			const uint8_t source = uint8_t(ID_ExtId >> 8);
			uint64_t uid;
			memcpy(&uid, DataFrame, sizeof(uid));
			if (source == CAN_ID) {
				if (!pending_private_id) {
					Unique_ID = uid;
					private_uid_valid = true;
				}
			} else if (pending_private_id && source == pending_private_id &&
					   uint32_t(HAL_GetTick() - private_id_time) < 50U &&
					   private_uid_valid && uid == Unique_ID) {
				CAN_ID = source;
				pending_private_id = 0;
			}
			return;
		}
		if (uint8_t((ID_ExtId&0xFF00)>>8) == CAN_ID && uint8_t(ID_ExtId) == Master_CAN_ID)
		{		
			if (int((ID_ExtId&0x3F000000)>>24) == 2)
			{
				Pos_Info.Angle =  uint16_to_float(DataFrame[0]<<8|DataFrame[1],P_MIN,P_MAX,16);
				Pos_Info.Speed =  uint16_to_float(DataFrame[2]<<8|DataFrame[3],V_MIN,V_MAX,16);			
				Pos_Info.Torque = uint16_to_float(DataFrame[4]<<8|DataFrame[5],T_MIN,T_MAX,16);				
				Pos_Info.Temp = (DataFrame[6]<<8|DataFrame[7])*0.1;
				error_code = uint8_t((ID_ExtId&0x3F0000)>>16);
				Pos_Info.pattern = uint8_t((ID_ExtId&0xC00000)>>22);
				++status_count;
			}
			else if (int((ID_ExtId&0x3F000000)>>24) == 17)
			{
				for (int index_num = 0; index_num <= 13; index_num++)
				{
					if ((DataFrame[1]<<8|DataFrame[0]) == Index_List[index_num])
						switch(index_num)
						{
							case 0:
								if ((ID_ExtId & 0xFF0000UL) == 0) {
									drw.run_mode.data = uint8_t(DataFrame[4]);
									++mode_read_count;
								}
								break;
							case 1:
								drw.iq_ref.data = Byte_to_float(DataFrame);
								break;
							case 2:
								drw.spd_ref.data = Byte_to_float(DataFrame);
								break;
							case 3:
								drw.imit_torque.data = Byte_to_float(DataFrame);
								break;
							case 4:
								drw.cur_kp.data = Byte_to_float(DataFrame);
								break;
							case 5:
								drw.cur_ki.data = Byte_to_float(DataFrame);
								break;
							case 6:
								drw.cur_filt_gain.data = Byte_to_float(DataFrame);
								break;
							case 7:
								drw.loc_ref.data = Byte_to_float(DataFrame);
								break;
							case 8:
								drw.limit_spd.data = Byte_to_float(DataFrame);
								break;
							case 9:
								drw.limit_cur.data = Byte_to_float(DataFrame);
								break;	
							case 10:
								drw.mechPos.data = Byte_to_float(DataFrame);
								break;	
							case 11:
								drw.iqf.data = Byte_to_float(DataFrame);
								break;	
							case 12:
								drw.mechVel.data =Byte_to_float(DataFrame);
								break;	
							case 13:
								drw.VBUS.data = Byte_to_float(DataFrame);
								break;	
						}
				}
			}
		}
	}
}
/*******************************************************************************
* @功能     		: RobStride电机获取设备ID和MCU（通信类型0）
* @参数         : None
* @返回值 			: bool
* @概述  				: None
*******************************************************************************/
bool RobStride_Motor::RobStride_Get_CAN_ID()
{
		uint8_t txdata[8] = {0};						   	//发送数据
		CAN_TxHeaderTypeDef TxMessage = {}; 	//发送邮箱
		TxMessage.IDE = CAN_ID_EXT;
		TxMessage.RTR = CAN_RTR_DATA;
		TxMessage.DLC = 8;
		TxMessage.ExtId = Communication_Type_Get_ID<<24|Master_CAN_ID <<8|CAN_ID;
	return Transmit(TxMessage, txdata);
}
/*******************************************************************************
* @功能     		: RobStride电机运控模式  （通信类型1）
* @参数1        : 力矩（-4Nm~4Nm）
* @参数2        : 目标角度(-4π~4π)
* @参数3        : 目标角速度(-30rad/s~30rad/s)
* @参数4        : Kp(0.0~500.0)
* @参数5        : Kp(0.0~5.0)
* @返回值 			: bool
* @概述  				: None
*******************************************************************************/
bool RobStride_Motor::RobStride_Motor_move_control(float Torque, float Angle, float Speed, float Kp, float Kd)
{
	uint8_t txdata[8] = {0};						   	//发送数据
	CAN_TxHeaderTypeDef TxMessage = {}; 					//发送邮箱
	Motor_Set_All.set_Torque = Torque;
	Motor_Set_All.set_angle = Angle;	
	Motor_Set_All.set_speed = Speed;
	Motor_Set_All.set_Kp = Kp;
	Motor_Set_All.set_Kd = Kd;
	if (!PrepareMode(move_control_mode)) return false;
	TxMessage.IDE = CAN_ID_EXT;
	TxMessage.RTR = CAN_RTR_DATA;
	TxMessage.DLC = 8;
	TxMessage.ExtId = Communication_Type_MotionControl<<24|float_to_uint(Motor_Set_All.set_Torque,T_MIN,T_MAX,16)<<8|CAN_ID;
	txdata[0] = float_to_uint(Motor_Set_All.set_angle, P_MIN,P_MAX, 16)>>8; 
	txdata[1] = float_to_uint(Motor_Set_All.set_angle, P_MIN,P_MAX, 16); 
	txdata[2] = float_to_uint(Motor_Set_All.set_speed, V_MIN,V_MAX, 16)>>8; 
	txdata[3] = float_to_uint(Motor_Set_All.set_speed, V_MIN,V_MAX, 16); 
	txdata[4] = float_to_uint(Motor_Set_All.set_Kp,KP_MIN, KP_MAX, 16)>>8; 
	txdata[5] = float_to_uint(Motor_Set_All.set_Kp,KP_MIN, KP_MAX, 16); 
	txdata[6] = float_to_uint(Motor_Set_All.set_Kd,KD_MIN, KD_MAX, 16)>>8; 
	txdata[7] = float_to_uint(Motor_Set_All.set_Kd,KD_MIN, KD_MAX, 16); 
	return Transmit(TxMessage, txdata) || AbortCommand();
}
//MIT模式使能
bool RobStride_Motor::RobStride_Motor_MIT_Enable()
{
	uint8_t txdata[8] = {0}; 	//定义发送数据数组
	CAN_TxHeaderTypeDef txMsg = {}; 	//发送邮箱
	txMsg.StdId = CAN_ID;
	txMsg.IDE = CAN_ID_STD;
	txMsg.RTR = CAN_RTR_DATA;
	txMsg.DLC = 8;
	txdata[0] = 0xFF;
	txdata[1] = 0xFF;
	txdata[2] = 0xFF;
	txdata[3] = 0xFF;
	txdata[4] = 0xFF;
	txdata[5] = 0xFF;
	txdata[6] = 0xFF;
	txdata[7] = 0xFC;
	return Transmit(txMsg, txdata);
}

//MIT模式失能
bool RobStride_Motor::RobStride_Motor_MIT_Disable()
{
	uint8_t txdata[8] = {0}; 	//定义发送数据数组
	CAN_TxHeaderTypeDef txMsg = {}; 	//发送邮箱
	txMsg.StdId = CAN_ID;
	txMsg.IDE = CAN_ID_STD;
	txMsg.RTR = CAN_RTR_DATA;
	txMsg.DLC = 8;
	txdata[0] = 0xFF;
	txdata[1] = 0xFF;
	txdata[2] = 0xFF;
	txdata[3] = 0xFF;
	txdata[4] = 0xFF;
	txdata[5] = 0xFF;
	txdata[6] = 0xFF;
	txdata[7] = 0xFD;
	return Transmit(txMsg, txdata);
}

//MIT模式清除或检查错误
bool RobStride_Motor::RobStride_Motor_MIT_ClearOrCheckError(uint8_t F_CMD)
{
	uint8_t txdata[8] = {0}; 	//定义发送数据数组
	CAN_TxHeaderTypeDef txMsg = {}; 	//发送邮箱
	txMsg.StdId = CAN_ID; 	//设置标准ID
	txMsg.IDE = CAN_ID_STD; 	//设置标识符类型
	txMsg.RTR = CAN_RTR_DATA; 	//设置远程传输请求
	txMsg.DLC = 8; 	//设置数据长度
	txdata[0] = 0xFF;
	txdata[1] = 0xFF;
	txdata[2] = 0xFF;
	txdata[3] = 0xFF;
	txdata[4] = 0xFF;
	txdata[5] = 0xFF;
	txdata[6] = F_CMD;
	txdata[7] = 0xFB;
	if (!WaitForMailbox()) return false;
	// RX can run before the foreground sees TXOK. Arm only when the
	// mailbox is ready and start the timeout after successful transmission.
	mit_fault_pending = false;
	mit_query_in_flight = true;
	mit_fault_pending = F_CMD != 0xFF;
	const bool sent = TransmitReady(txMsg, txdata);
	if (!sent) mit_fault_pending = false;
	mit_query_time = HAL_GetTick();
	mit_query_in_flight = false;
	return sent;
}

//MIT设置电机运行模式
bool RobStride_Motor::RobStride_Motor_MIT_SetMotorType(uint8_t F_CMD)
{
	uint8_t txdata[8] = {0}; 	//定义发送数据数组
	CAN_TxHeaderTypeDef txMsg = {}; 	//发送邮箱
	txMsg.StdId = CAN_ID; 	//设置标准ID
	txMsg.IDE = CAN_ID_STD; 	//设置标识符类型
	txMsg.RTR = CAN_RTR_DATA; 	//设置远程传输请求
	txMsg.DLC = 8; 	//设置数据长度
	txdata[0] = 0xFF;
	txdata[1] = 0xFF;
	txdata[2] = 0xFF;
	txdata[3] = 0xFF;
	txdata[4] = 0xFF;
	txdata[5] = 0xFF;
	txdata[6] = F_CMD;
	txdata[7] = 0xFC;
	return Transmit(txMsg, txdata);
}

// Section 6.9 replies with operating state, not an echo of the control type.
// Start from reset. Require fresh, fault-free feedback before issuing a target.
bool RobStride_Motor::StartMIT(MIT_TYPE mode)
{
	if (!MIT_Mode || mode < operationControl || mode > speedControl) return false;
	uint32_t previous = mit_status_count;
	if (!RobStride_Motor_MIT_SetMotorType(mode)) return false;
	for (int i = 0; i < 20 && mit_status_count == previous; ++i) HAL_Delay(1);
	if (mit_status_count == previous || mit_state != 0) return false;
	previous = mit_status_count;
	if (!RobStride_Motor_MIT_Enable()) return AbortCommand();
	for (int i = 0; i < 20 && mit_status_count == previous; ++i) HAL_Delay(1);
	if (mit_status_count == previous || mit_state != 0x80) {
		RobStride_Motor_MIT_Disable();
		return false;
	}
	MIT_Type = mode;
	return true;
}

//MIT设置电机ID
bool RobStride_Motor::RobStride_Motor_MIT_SetMotorId(uint8_t F_CMD)
{
	if (!F_CMD || F_CMD > 0x7F || F_CMD == CAN_ID) return false;
	if (pending_mit_id && uint32_t(HAL_GetTick() - mit_id_time) < 50U) return false;
	uint8_t txdata[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, F_CMD, 0xFA};
	CAN_TxHeaderTypeDef txMsg = {};
	txMsg.StdId = CAN_ID;
	txMsg.IDE = CAN_ID_STD;
	txMsg.RTR = CAN_RTR_DATA;
	txMsg.DLC = 8;
	if (!WaitForMailbox()) return false;
	mit_id_time = HAL_GetTick();
	pending_mit_id = F_CMD;
	if (!TransmitReady(txMsg, txdata)) {
		pending_mit_id = 0;
		return false;
	}
	mit_id_time = HAL_GetTick();
	// MotorId() changes only upon the identification reply.
	return true;
}



//MIT控制模式
bool RobStride_Motor::RobStride_Motor_MIT_Control(float Angle, float Speed, float Kp, float Kd, float Torque)
{
	uint8_t txdata[8] = {0}; 	//定义发送数据数组
	CAN_TxHeaderTypeDef txMsg = {}; 	//发送邮箱
	txMsg.StdId = CAN_ID; 	//设置标准ID
	txMsg.IDE = CAN_ID_STD; 	//设置标识符类型
	txMsg.RTR = CAN_RTR_DATA; 	//设置远程传输请求
	txMsg.DLC = 8; 	//设置数据长度
	txdata[0] = float_to_uint(Angle, MIT_P_MIN,MIT_P_MAX, 16)>>8;
	txdata[1] = float_to_uint(Angle, MIT_P_MIN,MIT_P_MAX, 16);
	txdata[2] = float_to_uint(Speed, V_MIN,V_MAX, 12)>>4;
	txdata[3] = float_to_uint(Speed, V_MIN,V_MAX, 12)<<4 | float_to_uint(Kp, KP_MIN, KP_MAX, 12)>>8;
	txdata[4] = float_to_uint(Kp, KP_MIN, KP_MAX, 12);
	txdata[5] = float_to_uint(Kd, KD_MIN, KD_MAX, 12)>>4;
	txdata[6] = float_to_uint(Kd, KD_MIN, KD_MAX, 12)<<4 | float_to_uint(Torque, T_MIN, T_MAX, 12)>>8;
	txdata[7] = float_to_uint(Torque, T_MIN, T_MAX, 12);
	return Transmit(txMsg, txdata);
}

//MIT位置模式
bool RobStride_Motor::RobStride_Motor_MIT_PositionControl(float position_rad, float speed_rad_per_s)
{
	uint8_t txdata[8] = {0}; 	//定义发送数据数组
	CAN_TxHeaderTypeDef txMsg = {}; 	//发送邮箱
	txMsg.StdId = (1 << 8) | CAN_ID; 	//设置标准ID
	txMsg.IDE = CAN_ID_STD; 	//设置标识符类型
	txMsg.RTR = CAN_RTR_DATA; 	//设置远程传输请求
	txMsg.DLC = 8; 	//设置数据长度
	memcpy(&txdata[0], &position_rad, 4); 	//将位置数据复制到发送数据数组中
	memcpy(&txdata[4], &speed_rad_per_s, 4); 	//将速度数据复制到发送数据数组中
	return Transmit(txMsg, txdata);
}
// MIT模式速度控制实现
bool RobStride_Motor::RobStride_Motor_MIT_SpeedControl(float speed_rad_per_s, float current_limit)
{
	uint8_t txdata[8] = {0}; 	//定义发送数据数组
	CAN_TxHeaderTypeDef txMsg = {}; 	//发送邮箱
	txMsg.StdId = (2 << 8) | CAN_ID;
	txMsg.IDE = CAN_ID_STD; 	//设置标识符类型
	txMsg.RTR = CAN_RTR_DATA; 	//设置远程传输请求
	txMsg.DLC = 8; 	//设置数据长度
	memcpy(&txdata[0], &speed_rad_per_s, 4);
	memcpy(&txdata[4], &current_limit, 4);
	return Transmit(txMsg, txdata);
}

//MIT零点设置模式
bool RobStride_Motor::RobStride_Motor_MIT_SetZeroPos()
{
	uint8_t txdata[8] = {0}; 	//定义发送数据数组
	CAN_TxHeaderTypeDef txMsg = {}; 	//发送邮箱
	txMsg.StdId = CAN_ID; 	//设置标准ID
	txMsg.IDE = CAN_ID_STD; 	//设置标识符类型
	txMsg.RTR = CAN_RTR_DATA; 	//设置远程传输请求
	txMsg.DLC = 8; 	//设置数据长度
	txdata[0] = 0xFF;
	txdata[1] = 0xFF;
	txdata[2] = 0xFF;
	txdata[3] = 0xFF;
	txdata[4] = 0xFF;
	txdata[5] = 0xFF;
	txdata[6] = 0xFF;
	txdata[7] = 0xFE;
	return Transmit(txMsg, txdata);
}

/*******************************************************************************
* @功能     		: RobStride电机位置模式(PP插补位置模式控制)
* @参数1        : 目标角速度(-30rad/s~30rad/s)
* @参数2        : 目标角度(-4π~4π)
* @返回值 			: bool
* @概述  				: None
*******************************************************************************/
bool RobStride_Motor::RobStride_Motor_Pos_control(float Speed, float Angle)
{
	if (!PrepareMode(Pos_control_mode)) return false;
	// Leave the configured acceleration unchanged. This API only accepts speed.
	if (!WriteAndConfirm(0x7024, Speed, 2) ||
		!WriteAndConfirm(0x7016, Angle, 2))
		return AbortCommand();
	return true;
}
/*******************************************************************************
* @功能     		: RobStride电机位置模式(CSP位置模式控制)
* @参数1        : 目标角度(-4π~4π)
* @参数2        : 目标角速度(0rad/s~44rad/s)
* @返回值 				: bool
* @概述  				: None
*******************************************************************************/
bool RobStride_Motor::RobStride_Motor_CSP_control(float Angle, float limit_spd)
{
	if (MIT_Mode) return RobStride_Motor_MIT_PositionControl(Angle, limit_spd);
	if (!PrepareMode(CSP_control_mode)) return false;
	if (!WriteAndConfirm(0x7017, limit_spd, 2) ||
		!WriteAndConfirm(0x7016, Angle, 2))
		return AbortCommand();
	return true;
}

/*******************************************************************************
* @功能     		: RobStride电机速度模式 
* @参数1        : 目标角速度(-30rad/s~30rad/s)
* @参数2        : 目标电流限制(0~23A)
* @返回值 			: bool
* @概述  				: None
*******************************************************************************/
bool RobStride_Motor::RobStride_Motor_Speed_control(float Speed, float limit_cur)
{
	const bool entering = drw.run_mode.data != Speed_control_mode || Pos_Info.pattern != 2 || error_code;
	if (!PrepareMode(Speed_control_mode)) return false;
	if (!WriteAndConfirm(0x7018, limit_cur, 2) ||
		(entering && !WriteAndConfirm(0x7022, 10, 2)) ||
		!WriteAndConfirm(0x700A, Speed, 2))
		return AbortCommand();
	return true;
}
/*******************************************************************************
* @功能     		: RobStride电机电流模式
* @参数         : 目标电流(-23~23A)
* @返回值 			: bool
* @概述  				: None
*******************************************************************************/
bool RobStride_Motor::RobStride_Motor_current_control(float current)
{
	if (!PrepareMode(Elect_control_mode)) return false;
	if (!WriteAndConfirm(0x7006, current, 2))
		return AbortCommand();
	output = current;
	return true;
}
/*******************************************************************************
* @功能     	: RobStride电机零点模式(电机回到机械零点)
* @参数         : None
* @返回值 		: bool
* @概述  		: None
*******************************************************************************/
bool RobStride_Motor::RobStride_Motor_Set_Zero_control()
{
	return Set_RobStride_Motor_parameter(0x7005, Set_Zero_mode, Set_mode);
}
/*******************************************************************************
* @功能     		: RobStride电机使能 （通信类型3）
* @参数         : None
* @返回值 			: bool
* @概述  				: None
*******************************************************************************/
bool RobStride_Motor::Enable_Motor()
{
	if (MIT_Mode)
	{
		return RobStride_Motor_MIT_Enable();
	}
	else
	{
		uint8_t txdata[8] = {0};				//发送数据
		CAN_TxHeaderTypeDef TxMessage = {}; 	//发送邮箱
		
		TxMessage.IDE = CAN_ID_EXT;
		TxMessage.RTR = CAN_RTR_DATA;
		TxMessage.DLC = 8;
		TxMessage.ExtId = Communication_Type_MotorEnable<<24|Master_CAN_ID<<8|CAN_ID;
		return Transmit(TxMessage, txdata);
	}
}
/*******************************************************************************
* @功能     		: RobStride电机失能 （通信类型4）
* @参数         : 是否清除错误位（0不清除 1清除）
* @返回值 			: bool
* @概述  				: None
*******************************************************************************/
bool RobStride_Motor::Disenable_Motor(uint8_t clear_error)
{
	if (MIT_Mode)
	{
		return RobStride_Motor_MIT_Disable();
	}
	else
	{
		uint8_t txdata[8] = {0};					   	//发送数据
		CAN_TxHeaderTypeDef TxMessage = {}; 	//发送邮箱

		drw.run_mode.data = -1;
		txdata[0] = clear_error;
		TxMessage.IDE = CAN_ID_EXT;
		TxMessage.RTR = CAN_RTR_DATA;
		TxMessage.DLC = 8;
		TxMessage.ExtId = Communication_Type_MotorStop<<24|Master_CAN_ID<<8|CAN_ID;
		return Transmit(TxMessage, txdata);
	}

}
/*******************************************************************************
* @功能     		: RobStride电机写入参数 （通信类型18）
* @参数1        : 参数地址
* @参数2        : 参数数值
* @参数3        : 选择是传入控制模式 还是其他参数 （Set_mode设置控制模式 Set_parameter设置参数）
* @返回值 			: bool
* @概述  				: None
*******************************************************************************/
bool RobStride_Motor::Set_RobStride_Motor_parameter(uint16_t Index, float Value, char Value_mode)
{
	return WriteParameter(Index, Value, Value_mode, -1);
}

// During motion setup each Type 18 write must be followed by a fresh Type 2
// status in the expected state. The raw parameter API remains transmit-only.
bool RobStride_Motor::WriteAndConfirm(uint16_t index, float value, int state)
{
	return WriteParameter(index, value, index == 0x7005 ? Set_mode : Set_parameter, state);
}

bool RobStride_Motor::WriteParameter(uint16_t Index, float Value, char Value_mode, int state)
{
	uint8_t txdata[8] = {0};						   	//发送数据
	CAN_TxHeaderTypeDef TxMessage = {}; 	//发送邮箱
	TxMessage.IDE = CAN_ID_EXT;
	TxMessage.RTR = CAN_RTR_DATA;
	TxMessage.DLC = 8;
	TxMessage.ExtId = Communication_Type_SetSingleParameter<<24|Master_CAN_ID<<8|CAN_ID;
	txdata[0] = Index;
	txdata[1] = Index>>8;
	txdata[2] = 0x00;
	txdata[3] = 0x00;	
	if (Value_mode == 'p')
	{
		memcpy(&txdata[4],&Value,4);
	}
	else if (Value_mode == 'j')
	{
		if (Index == 0x7005) drw.run_mode.data = -1;
		txdata[4] = (uint8_t)Value;
		txdata[5] = 0x00;	
		txdata[6] = 0x00;	
		txdata[7] = 0x00;	
	}
	else return false;
	if (!WaitForMailbox()) return false;
	const uint32_t previous = status_count;
	if (state >= 0 && (Pos_Info.pattern != state || error_code)) return false;
	if (!TransmitReady(TxMessage, txdata)) return false;
	return state < 0 || WaitForState(previous, state);
}
/*******************************************************************************
* @功能     		: RobStride电机单个参数读取 （通信类型17）
* @参数         : 参数地址
* @返回值 			: bool
* @概述  				: None
*******************************************************************************/
bool RobStride_Motor::Get_RobStride_Motor_parameter(uint16_t Index)
{
	uint8_t txdata[8] = {0};						   	//发送数据
	CAN_TxHeaderTypeDef TxMessage = {}; 	//发送邮箱
	txdata[0] = Index;
	txdata[1] = Index>>8;
	TxMessage.IDE = CAN_ID_EXT;
	TxMessage.RTR = CAN_RTR_DATA;
	TxMessage.DLC = 8;
	TxMessage.ExtId = Communication_Type_GetSingleParameter<<24|Master_CAN_ID<<8|CAN_ID;
	return Transmit(TxMessage, txdata);
}
/*******************************************************************************
* @功能     		: RobStride电机设置CAN_ID （通信类型7）
* @参数         : 修改后（预设）CANID
* @返回值 			: bool
* @概述  				: None
*******************************************************************************/
bool RobStride_Motor::Set_CAN_ID(uint8_t new_id)
{
	if (MIT_Mode || !new_id || new_id == CAN_ID || new_id == Master_CAN_ID) return false;
	if (pending_private_id && uint32_t(HAL_GetTick() - private_id_time) < 50U) return false;
	pending_private_id = 0;
	private_uid_valid = false;
	if (!RobStride_Get_CAN_ID()) return false;
	for (int i = 0; i < 20 && !private_uid_valid; ++i) HAL_Delay(1);
	if (!private_uid_valid) return false;
	if (!StopAndConfirm()) return false;
	uint8_t txdata[8] = {0};
	CAN_TxHeaderTypeDef TxMessage = {};
	TxMessage.IDE = CAN_ID_EXT;
	TxMessage.RTR = CAN_RTR_DATA;
	TxMessage.DLC = 8;
	TxMessage.ExtId = Communication_Type_Can_ID<<24 | new_id<<16 | Master_CAN_ID<<8 | CAN_ID;
	if (!WaitForMailbox()) return false;
	private_id_time = HAL_GetTick();
	pending_private_id = new_id;
	if (!TransmitReady(TxMessage, txdata)) {
		pending_private_id = 0;
		return false;
	}
	private_id_time = HAL_GetTick();
	// The receive callback updates the address after the matching broadcast.
	return true;
}
/*******************************************************************************
* @功能     		: RobStride电机设置机械零点 （通信类型6）
* @参数         : None
* @返回值 			: bool
* @概述  				: 会把当前电机位置设为机械零位， 会先失能电机, 再使能电机
*******************************************************************************/
bool RobStride_Motor::Set_ZeroPos()
{
	if (MIT_Mode || !StopAndConfirm()) return false;
	uint8_t txdata[8] = {0};						   	//发送数据
	CAN_TxHeaderTypeDef TxMessage = {}; 	//发送邮箱
	TxMessage.IDE = CAN_ID_EXT;
	TxMessage.RTR = CAN_RTR_DATA;
	TxMessage.DLC = 8;
	TxMessage.ExtId = Communication_Type_SetPosZero<<24|Master_CAN_ID<<8|CAN_ID;
	txdata[0] = 1;
	const uint32_t previous = status_count;
	if (!Transmit(TxMessage, txdata) || !WaitForState(previous, 0)) return false;
	return Enable_Motor();
}

/*******************************************************************************
* @功能     		: RobStride电机数据保存 （通信类型22）
* @参数      		: None
* @返回值 				: bool
* @概述  				: 会把当前单参数写入表中的数据写为默认值，重新上电后参数保持为此指令运行时的参数
*******************************************************************************/
bool RobStride_Motor::RobStride_Motor_MotorDataSave()
{
	uint8_t txdata[8] = {0};				//发送数据
	CAN_TxHeaderTypeDef TxMessage = {}; 	//发送邮箱
	TxMessage.IDE = CAN_ID_EXT;
	TxMessage.RTR = CAN_RTR_DATA;
	TxMessage.DLC = 8;
	TxMessage.ExtId = Communication_Type_MotorDataSave<<24|Master_CAN_ID<<8|CAN_ID;
	txdata[0] = 0x01;
	txdata[1] = 0x02;
	txdata[2] = 0x03;
	txdata[3] = 0x04;
	txdata[4] = 0x05;
	txdata[5] = 0x06;
	txdata[6] = 0x07;
	txdata[7] = 0x08;
	return Transmit(TxMessage, txdata);
}

/*******************************************************************************
* @功能     		: RobStride电机波特率修改 （通信类型23）
* @参数      		: 波特率模式:	 01（1M）
									02（500K）
									03（250K）
									04（125K）
* @返回值 				: bool
* @概述  				: 将电机波特率修改为对应的值，例如参数为01，波特率修改为1M
*******************************************************************************/
bool RobStride_Motor::RobStride_Motor_BaudRateChange(uint8_t F_CMD)
{
	uint8_t txdata[8] = {0};				//发送数据
	CAN_TxHeaderTypeDef TxMessage = {}; 	//发送邮箱
	TxMessage.IDE = CAN_ID_EXT;
	TxMessage.RTR = CAN_RTR_DATA;
	TxMessage.DLC = 8;
	TxMessage.ExtId = Communication_Type_BaudRateChange<<24|Master_CAN_ID<<8|CAN_ID;
	txdata[0] = 0x01;
	txdata[1] = 0x02;
	txdata[2] = 0x03;
	txdata[3] = 0x04;
	txdata[4] = 0x05;
	txdata[5] = 0x06;
	txdata[6] = F_CMD;
	txdata[7] = 0x08;	//这一字节无所谓，填什么都可以，这里写的是0x08
	return Transmit(TxMessage, txdata);
}

/*******************************************************************************
* @功能     		: RobStride电机主动上报设置 （通信类型24）
* @参数      		: 上报模式：	00（关闭）
														01（开启）
* @返回值 				: bool
* @概述  				: 开启/关闭 电机主动上报，默认上报周期为10ms
*******************************************************************************/
bool RobStride_Motor::RobStride_Motor_ProactiveEscalationSet(uint8_t F_CMD)
{
	uint8_t txdata[8] = {0};				//发送数据
	CAN_TxHeaderTypeDef TxMessage = {}; 	//发送邮箱
	TxMessage.IDE = CAN_ID_EXT;
	TxMessage.RTR = CAN_RTR_DATA;
	TxMessage.DLC = 8;
	TxMessage.ExtId = Communication_Type_ProactiveEscalationSet<<24|Master_CAN_ID<<8|CAN_ID;
	txdata[0] = 0x01;
	txdata[1] = 0x02;
	txdata[2] = 0x03;
	txdata[3] = 0x04;
	txdata[4] = 0x05;
	txdata[5] = 0x06;
	txdata[6] = F_CMD;
	txdata[7] = 0x08;	//这一字节无所谓，填什么都可以，这里写的是0x08
	return Transmit(TxMessage, txdata);
}

/*******************************************************************************
* @功能     		: RobStride电机协议修改 （通信类型25）
* @参数      		: 协议类型：		00（私有协议）
										01（Canopen）
										02（MIT协议）
* @返回值 				: bool
* @概述  				: None
*******************************************************************************/
bool RobStride_Motor::RobStride_Motor_MIT_MotorModeSet(uint8_t F_CMD)
{
	uint8_t txdata[8] = {0};				//发送数据
	CAN_TxHeaderTypeDef TxMessage = {}; 	//发送邮箱
	TxMessage.IDE = CAN_ID_STD;
	TxMessage.RTR = CAN_RTR_DATA;
	TxMessage.DLC = 8;
	TxMessage.StdId = CAN_ID;
	txdata[0] = 0xFF;
	txdata[1] = 0xFF;
	txdata[2] = 0xFF;
	txdata[3] = 0xFF;
	txdata[4] = 0xFF;
	txdata[5] = 0xFF;
	txdata[6] = F_CMD;
	txdata[7] = 0xFD;	//这一字节无所谓，填什么都可以，这里写的是0x08
	return Transmit(TxMessage, txdata);
}


/*******************************************************************************
* @功能     		: RobStride电机数据的参数地址初始化
* @参数         : 数据的参数地址数组
* @返回值 			: void
* @概述  				: 会在创建电机类时自动调用
*******************************************************************************/
data_read_write::data_read_write(const uint16_t *index_list)
{
	run_mode.index = index_list[0];
	iq_ref.index = index_list[1];
	spd_ref.index = index_list[2];
	imit_torque.index = index_list[3];
	cur_kp.index = index_list[4];
	cur_ki.index = index_list[5];
	cur_filt_gain.index = index_list[6];
	loc_ref.index = index_list[7];
	limit_spd.index = index_list[8];
	limit_cur.index = index_list[9];
	mechPos.index = index_list[10];
	iqf.index = index_list[11];
	mechVel.index = index_list[12];
	VBUS.index = index_list[13];	
	rotation.index = index_list[14];
}

bool RobStride_Motor::RobStride_Motor_MotorModeSet(uint8_t F_CMD)
{
	uint8_t txdata[8] = {0};						   	//发送数据
	CAN_TxHeaderTypeDef TxMessage = {}; 	//发送邮箱
	TxMessage.IDE = CAN_ID_EXT;
	TxMessage.RTR = CAN_RTR_DATA;
	TxMessage.DLC = 8;
	TxMessage.ExtId = Communication_Type_MotorModeSet<<24|Master_CAN_ID<<8|CAN_ID;
	txdata[0] = 0x01;
	txdata[1] = 0x02;
	txdata[2] = 0x03;
	txdata[3] = 0x04;
	txdata[4] = 0x05;
	txdata[5] = 0x06;
	txdata[6] = F_CMD;
	txdata[7] = 0x08;	//这个一位随便填，此处填0x08
	return Transmit(TxMessage, txdata);
}

#include "Function.h"
#include "cordic.h"

uint16_t ADC_CODE[4];   //ADC外设到内存地址
int32_t PWM_Duty;  					//PWM占空比变量
sys_state_struct sys_state;
void sys_state_init()
{
	//系统状态变量初始化
	sys_state.get_Vac_in=0;
	sys_state.pll_lock=0;
}
//////////////////////二阶广义积分器结构体变量/////////////////////////////
SOGI_TypeDef SOGI_U; 				//交流电压的二阶广义积分器结构体变量
SOGI_TypeDef SOGI_I; 				//交流电流的二阶广义积分器结构体变量
///////////////////////////////////////////////////////////////////////////
void sys_init(void) //系统初始化
{
	SOGI_Parameter_Init(&SOGI_U, 0.4f, 3.125e-5f, 314.15926f);  	 //电压SOGI初始化
	SOGI_Parameter_Init(&SOGI_I, 0.4f, 3.125e-5f, 314.15926f); 		//电流SOGI初始化
	off_average_contrl_pid_init();
	Fast_control_init();
	SOGI_pll_lock_init();
	PQ_control_init();
	Low_pass_filter_init(&LP_filter_PQ_power,0.002488f,0.002488f,0.9951f);  //有功功率低通滤波器初始化
}

/////////////////////////锁相环函数/////////////////////////////////////////////////
SOGI_pll_lock_struct SOGI_pll_lock_U; //电压锁相环结构体变量
f32_pi_TypeDef U_pll_lock_pi; //电压锁相环pi控制变量
SOGI_pll_lock_struct SOGI_pll_lock_I; //电流锁相环结构体变量
f32_pi_TypeDef I_pll_lock_pi; //电流锁相环pi控制变量
////////////////////////////////////////////////////////////////////////////////////
void SOGI_pll_lock_init()
{
	//锁相环初始化函数
	U_pll_lock_pi.Kp = 10;
	U_pll_lock_pi.Ki = 0.52;

	SOGI_pll_lock_U.D_out = 0;
	SOGI_pll_lock_U.pll_pi_out = 0;
	SOGI_pll_lock_U.pll_wt=0;
	SOGI_pll_lock_U.Q_out = 0;
	
	I_pll_lock_pi.Kp = 10;
	I_pll_lock_pi.Ki = 0.52;

	SOGI_pll_lock_I.D_out = 0;
	SOGI_pll_lock_I.pll_pi_out = 0;
	SOGI_pll_lock_I.pll_wt=0;
	SOGI_pll_lock_I.Q_out = 0;
	
}
void SOGI_pll_lock(SOGI_pll_lock_struct *__pll_lock,
					f32_pi_TypeDef *__pll_pi,
					SOGI_TypeDef *SOGI
					)
{
	//锁相环函数
	float sinTheta,cosTheta;
	Calculate_Float_Sin_Cos(__pll_lock->pll_wt,&sinTheta, &cosTheta);
	arm_park_f32(SOGI->ua0, SOGI->ub0, &__pll_lock->Q_out, &__pll_lock->D_out, sinTheta, cosTheta);// 0.7us	
	__pll_lock->pll_pi_out = f32_pi_carculate(__pll_pi,__pll_lock->Q_out); 
	__pll_lock->pll_pi_out = __pll_lock->pll_pi_out + 314.15926f;
	__pll_lock->pll_wt =__pll_lock->pll_wt + __pll_lock->pll_pi_out*Ts;
	
	if(__pll_lock->pll_wt > pi2)
		__pll_lock->pll_wt = __pll_lock->pll_wt - pi2;
	else if(__pll_lock->pll_wt < - pi2)
		__pll_lock->pll_wt = __pll_lock->pll_wt + pi2;	
}


void PWM_set( int32_t __PWM_Duty) //装载PWM
{
	if(__PWM_Duty>=54400)
	{
		__PWM_Duty = 54400;
	}
	if(__PWM_Duty<=20)
	{
		__PWM_Duty = 20;
	}
	HRTIM1->sTimerxRegs[HRTIM_TIMERINDEX_TIMER_A].CMP2xR =	__PWM_Duty ; //Q1PWM上升沿寄存器更新
	HRTIM1->sTimerxRegs[HRTIM_TIMERINDEX_TIMER_A].CMP3xR =	__PWM_Duty>>2 ; //Q1PWM上升沿寄存器更新
	HRTIM1->sTimerxRegs[HRTIM_TIMERINDEX_TIMER_B].CMP2xR = __PWM_Duty; //Q1PWM上升沿寄存器更新
}

Average_TypeDef AC_U_I_average;//平均值控制结构体
Average_TypeDef DC_U_I_average;//平均值控制结构体
void getAcOutAverage(Average_TypeDef *pamer,int16_t ADC_U,int16_t ADC_I,int16_t i)
{
	//获取输出电压电流平均值  
	int16_t Vo;
	Vo = (ADC_U);  //得到输出电压
	pamer->uo_sum = pamer->uo_sum + Vo*Vo - pamer->uo_code[i]*pamer->uo_code[i];
	pamer->uo_code[i] = Vo;
	arm_sqrt_q31((pamer->uo_sum/640)>>7,&pamer->uo_average);
	pamer->uo_average = pamer->uo_average>>12;
	int16_t Io;
	Io = (ADC_I); //得到输出电流
	pamer->io_sum = pamer->io_sum + Io*Io - pamer->io_code[i]*pamer->io_code[i];
	pamer->io_code[i] = Io;
	arm_sqrt_q31((pamer->io_sum/640)>>7,&pamer->io_average);
	pamer->io_average = pamer->io_average>>12;
}
void getDcOutAverage(Average_TypeDef *pamer,int16_t ADC_U,int16_t ADC_I,int16_t i)
{
	//获取输出电压电流平均值  
	int16_t Vo;
	Vo = (ADC_U);  //得到输出电压
	pamer->uo_sum = pamer->uo_sum + Vo - pamer->uo_code[i];
	pamer->uo_code[i] = Vo;
	pamer->uo_average = pamer->uo_sum/640;
	int16_t Io;
	Io = (ADC_I - ADC2_Offset); //得到输出电流
	pamer->io_sum = pamer->io_sum + Io - pamer->io_code[i];
	pamer->io_code[i] = Io;
	pamer->io_average = pamer->io_sum/640 ;
}
/////////////////////////////////////////////////////////
f32_pi_TypeDef Off_grid_pid_U;  	//离网控制pid参数
Off_grid_Average_pi OFF_UI_;  //离网控制结构体变量
void off_average_contrl_pid_init()
{
	//离网电压平均控制PI参数初始化
	OFF_UI_.now_yo_goal = 20.0f; //平均电压控制的目标电压
	Off_grid_pid_U.Kp = 240;
	Off_grid_pid_U.Ki = 0.1;

}

void off_uo_average_contrl(Off_grid_Average_pi *OFF_UI_,
				f32_pi_TypeDef *Off_grid_pid_U,
				Average_TypeDef *pamer,
				float wt,
				int32_t *PWMDuty
)
{ 
	//电压平均值控制法
	//离网pi
	float error;
	error = OFF_UI_->now_yo_goal - pamer->uo_average*ADC1_scaling_factor; //得到输出电压差值
	OFF_UI_->now_yo_pi_out = f32_pi_carculate(Off_grid_pid_U, error);  // 计算PID输出
	*PWMDuty = OFF_UI_->now_yo_pi_out*arm_sin_f32(wt) + 21250;
}
Fast_control_struct I_Fast_loop;  //电流快环
f32_pi_TypeDef I_Fast_pi; //电流快环pi参数
void Fast_control_init()
{
	//快环控制参数初始化
	I_Fast_loop.Io_REF = 0.5f;//启动时不易太大 后面通过程序慢慢变大
	I_Fast_pi.Kp = 1.9f;
	I_Fast_pi.Ki = 0.8;

}
void Fast_I_control(Fast_control_struct *I_Fast,
					f32_pi_TypeDef *__I_Fast_pi,
					float wt ,
					int16_t ADC_I,
					int32_t *PWMDuty)
{
	//电流内环，闭环控制
	float Io = ADC_I*ADC0_scaling_factor;  //输出电电流实际电压值
	float Io_ref = I_Fast->Io_REF*arm_sin_f32(wt);
	
	I_Fast->pi_out = f32_pi_carculate(__I_Fast_pi,Io_ref - Io);
	*PWMDuty = 21250 + I_Fast->pi_out*708.0f;
}
//////////////////////////////////////////
PQ_power_srtuct PQ_power; //功率结构体变量
LP_filter_TypeDef LP_filter_PQ_power; //功率低通滤波器


void get_PQ_power(PQ_power_srtuct *_PQ_power,
				SOGI_pll_lock_struct *U__pll_lock,
				SOGI_pll_lock_struct *I__pll_lock,
				LP_filter_TypeDef *__LP_filter_PQ,
					float __wt_differ)
{
	//获取无功功率和有功功率

	_PQ_power->Apparent_power = U__pll_lock->D_out*I__pll_lock->D_out*power_scaling;
	Low_pass_filter(__LP_filter_PQ,_PQ_power->Apparent_power);
	Calculate_Float_Sin_Cos(__wt_differ,&_PQ_power->sinVal, &_PQ_power->cosVal);
	_PQ_power->Active_power = _PQ_power->cosVal*__LP_filter_PQ->uo0;
	_PQ_power->Reactive_power = _PQ_power->sinVal*__LP_filter_PQ->uo0;
}
////////////////////////////////////////////////////////
f32_pi_TypeDef PQ_control_pi; //PQ控制pi结构体
void PQ_control_init()
{
	//pq控制初始化
	PQ_control_pi.Kp = 1;
	PQ_control_pi.Ki = 0.01;
	PQ_control_pi.inte=0;
}

//+wt输出负无功
float PQ_control(PQ_power_srtuct *_PQ_power,f32_pi_TypeDef  *__PI,float cosVal)
{
	//PQ控制
	float wt;
	wt = f32_pi_carculate(__PI, cosVal - _PQ_power->cosVal);  // 计算PID输出
	if(wt>0.9)
		wt = 0.9;
	if(wt<-0.9)
		wt = -0.9;
	return wt; 
}

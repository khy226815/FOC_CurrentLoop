/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * <h2><center>&copy; Copyright (c) 2025 STMicroelectronics.
  * All rights reserved.</center></h2>
  *
  * This software component is licensed by ST under BSD 3-Clause license,
  * the "License"; You may not use this file except in compliance with the
  * License. You may obtain a copy of the License at:
  *                        opensource.org/licenses/BSD-3-Clause
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "adc.h"
#include "dma.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
/* For No Position Sensor Foc*/
#include "stdint.h"
#include "stdarg.h"
#include "stdio.h"
#include "Foc_Function.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct
{
    uint16_t HallState;
}Count;
typedef struct
{
    uint16_t HallTaskFlag;
    uint16_t uart_TaskFlag;
} TaskCount;
typedef struct
{
	float Speed;
	uint16_t TimCountCurrent;
	uint16_t TimCountLast1;
	int32_t TimDrillCurrent;
	int32_t TimDrillLast1;
	void (*Stop)(void);
}
MotorParamter;
typedef struct 
{
    float Kp;
    float ki;
    float kd;
    float err;
    float err_last;
    float err_total;
    float output;
    float integrate_up;
    float integrate_down;
    float output_up;
    float output_down;
}PidParameter,*PidParameterPoint;
typedef struct 
{
    float x1, x2;
    float y1, y2;
} SecondOrderIIRFilter;
typedef struct
{
	float A[2];
	float B[3];
}IIR_2OrderCoeffs;
typedef struct 
{
    float x[2];
    float y[2];
} IIR_2OrderParam;
typedef struct
{
	float A[3];
	float B[4];
}IIR_3OrderCoeffs;
typedef struct 
{
    float x[3];
    float y[3];
} IIR_3OrderParam;
#define FIR_FILTER_TAPS 60
typedef struct 
{
    float history[FIR_FILTER_TAPS]; 
    int last_index;                 
} FirFilterData;
float PidCalculate(PidParameterPoint  PidParam,float CurrentValue,float TargetValue)
{
    PidParam->err_last=PidParam->err;
    PidParam->err=TargetValue-CurrentValue;
    PidParam->err_total=PidParam->err_total+PidParam->err;
    if(PidParam->err_total>PidParam->integrate_up){PidParam->err_total = PidParam->integrate_up;}
    else if(PidParam->err_total<PidParam->integrate_down){PidParam->err_total = PidParam->integrate_down;}
    PidParam->output=
        PidParam->Kp*PidParam->err+
        PidParam->ki*PidParam->err_total+
        PidParam->kd*(PidParam->err-PidParam->err_last);
    if(PidParam->output > PidParam->output_up){PidParam->output = PidParam->output_up;}
    else if(PidParam->output < PidParam->output_down){PidParam->output = PidParam->output_down;}
    return PidParam->output;
}
void PidParameterSetToZero(PidParameterPoint p)
{
    p->Kp=0;
    p->ki=0;
    p->kd=0;
    p->err=0;
    p->err_last=0;
    p->err_total=0;
    p->output=0;
    p->integrate_up=0;
    p->integrate_down=0;
    p->output_up=0;
    p->output_down=0;
}
#define b0 (0.00554286f)
#define b1 (0.01108573f)
#define b2 (0.00554286f)
#define a1 (-1.77863197f)
#define a2 (0.80080343f)  
float FilterSecond_update(SecondOrderIIRFilter *filter, float new_input)
{
    float output = (b0 * new_input) + (b1 * filter->x1) + (b2 * filter->x2)
                   - (a1 * filter->y1) - (a2 * filter->y2);
    filter->x2 = filter->x1;
    filter->x1 = new_input;

    filter->y2 = filter->y1;
    filter->y1 = output;
    return output;
}
float IIR_2Order_Update(IIR_2OrderParam * Data,IIR_2OrderCoeffs Coeffs,float NewData)
{
	float output;
	output= Coeffs.B[0]*NewData + Coeffs.B[1]*Data->x[0] + Coeffs.B[2]*Data->x[1] -
					(Coeffs.A[0]*Data->y[0]+Coeffs.A[1]*Data->y[1]);

	Data->x[1]=Data->x[0];
	Data->x[0]=NewData;
	Data->y[1]=Data->y[0];
	Data->y[0]=output;
	return output;
}
float IIR_3Order_Update(IIR_3OrderParam * Data,IIR_3OrderCoeffs Coeffs,float NewData)
{
	float output;
	output= Coeffs.B[0]*NewData + Coeffs.B[1]*Data->x[0] + Coeffs.B[2]*Data->x[1] + Coeffs.B[3]*Data->x[2]-
					(Coeffs.A[0]*Data->y[0]+Coeffs.A[1]*Data->y[1]+Coeffs.A[2]*Data->y[2]);

	Data->x[2]=Data->x[1];
	Data->x[1]=Data->x[0];
	Data->x[0]=NewData;
	Data->y[2]=Data->y[1];
	Data->y[1]=Data->y[0];
	Data->y[0]=output;
	return output;
}
const float fir_coeffs[FIR_FILTER_TAPS] =  \
{
    -0.00026737f, -0.00074814f, -0.00104875f, -0.00100595f, -0.00046825f,
    0.00057821f,  0.00187551f,  0.00286443f,  0.00284632f,  0.00132546f,
    -0.00160330f, -0.00503876f, -0.00742391f, -0.00711417f, -0.00320138f,
    0.00375498f,  0.01149207f,  0.01656952f,  0.01562289f,  0.00695932f,
    -0.00813640f, -0.02502416f, -0.03662334f, -0.03550611f, -0.01655142f,
    0.02077413f,  0.07141874f,  0.12555241f,  0.17107111f,  0.19705631f,
    0.19705631f,  0.17107111f,  0.12555241f,  0.07141874f,  0.02077413f,
    -0.01655142f, -0.03550611f, -0.03662334f, -0.02502416f, -0.00813640f,
    0.00695932f,  0.01562289f,  0.01656952f,  0.01149207f,  0.00375498f,
    -0.00320138f, -0.00711417f, -0.00742391f, -0.00503876f, -0.00160330f,
    0.00132546f,  0.00284632f,  0.00286443f,  0.00187551f,  0.00057821f,
    -0.00046825f, -0.00100595f, -0.00104875f, -0.00074814f, -0.00026737f
};

void FirFilter_init(FirFilterData* filter) 
{
    memset(filter->history, 0, sizeof(filter->history));
    filter->last_index = 0;
}
float FirFilter_Update(FirFilterData* filter, float new_input) 
{
    filter->history[filter->last_index] = new_input;

    float output = 0.0f;
    int current_index = filter->last_index;
    for (int i = 0; i < FIR_FILTER_TAPS; i++) {
        output =output+ fir_coeffs[i] * filter->history[current_index];
        
        if (current_index == 0) {
            current_index = FIR_FILTER_TAPS - 1;
        } else {
            current_index--;
        }
    }
    filter->last_index++;
    if (filter->last_index >= FIR_FILTER_TAPS) {
        filter->last_index = 0;
    }

    return output;
}
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define User_TimAndAdcItCountFlag 0

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
TaskCount TaskN={0};
Count   HallCount={0};
float Theta=0;
//static uint16_t c1,c2;
//static uint16_t U,V,W;
int32_t Tim5EncodeUpDownFlowCount;
uint32_t Vrefint=0;
TwoPhaseComponents  AlphaBeta,Dq;
CCRN    Tim1_Ccr;
volatile MotorParamter Motor1;
struct
{
    float U;
    float V;
    float W;
} I_Current;
#define SampleNumber  400
struct U_offset
{
	IIR_2OrderCoeffs iirCoeffs;
	IIR_2OrderParam iirParam;
	float iir_output;
	PidParameter Offset_pid;
	float Err1;
	float Bef;
	float Volt_ref;
	float PidOut;
	float Add;
	float integral;
};
struct IirFilter2Order
{
	IIR_2OrderCoeffs iirCoeffs;
	IIR_2OrderParam iirParam;
};
struct IirFilter3Order
{
	IIR_3OrderCoeffs iirCoeffs;
	IIR_3OrderParam iirParam;
};
struct Smo
{
	float IAlphaObs;
	float IBetaObs;
	float EefAlpha;
	float EefBeta;
	float IAlphaObserve[SampleNumber];
	float IBetaObsever[SampleNumber];
	float BefAlphaObserve[SampleNumber];
	float BefBetaObserve[SampleNumber];
	float ThetaObserve[SampleNumber];
	float ObseverSpeed[SampleNumber];
//	struct IirFilter3Order BefAlphaFilter;
//	struct IirFilter3Order BefBetaFilter;
//	struct IirFilter3Order SpeedFilter;
	struct IirFilter2Order BefAlphaFilter;
	struct IirFilter2Order BefBetaFilter;
	struct IirFilter3Order SpeedFilter;
//	IIR_3OrderCoeffs iirCoeffs;
//	IIR_3OrderParam iirParam;
};
struct Pll
{
	float TargetTheta;
	float CurrentTheta;
	PidParameter PllPid;
	float ObseverSpeed;
	float ObseverTheta;
	float Integral;
};
struct IfStart
{
	float Theta;
	
};
struct
{
	float Theta;
	float R;
	float L;
	float Flux;
	uint16_t SpeedCount;
	uint16_t T1[SampleNumber];
	uint16_t C1[SampleNumber];
	uint16_t OnePhaseVolt1[SampleNumber];
	uint16_t OnePhaseVolt2[SampleNumber];
	uint16_t OnePhaseVolt3[SampleNumber];
	float OnePhaseCurrent1[SampleNumber];
	float OnePhaseCurrent2[SampleNumber];
	float OnePhaseCurrent3[SampleNumber];
	float CurrentFilter1[SampleNumber];
	float CurrentFilter2[SampleNumber];
	float CurrentFilter3[SampleNumber];
	float ThetaBuffer[SampleNumber];
	float Alpha[SampleNumber];
	float Beta[SampleNumber];
	float Id[SampleNumber];
	float Iq[SampleNumber];
	float PidIq[SampleNumber];
	float PidId[SampleNumber];
	float Offset1[SampleNumber];
	float TargetTheta[SampleNumber];
	float ObseverTheta[SampleNumber];
	float PllObseverSpeed[SampleNumber];
	float PllObseverTheta[SampleNumber];
	float TargetSpeed;
	uint32_t count;
	uint16_t Flag;
	ThreePhaseComponents Volt;
	ThreePhaseComponents Current;
	int32_t Tim1;
	int32_t Adc1;
	float FilterOutput1;
	float FilterOutput2;
	float FilterOutput3;
	SecondOrderIIRFilter FileterParam1;
	SecondOrderIIRFilter FileterParam2;
	SecondOrderIIRFilter FileterParam3;
	FirFilterData   Fir1;
	FirFilterData   Fir2;
	FirFilterData   Fir3;
	IIR_3OrderParam IIR1;
	IIR_3OrderParam IIR2;
	IIR_3OrderParam IIR3;
	IIR_3OrderParam SpeedFilterParam;
	IIR_3OrderCoeffs IIRCoeffs_Sample10000_CutOff500;
	IIR_3OrderCoeffs IIRCoeffs_Sample500_CutOff100;
	float SpeedOutput;
	struct U_offset OnePhaseCurrentOffset;
	struct Smo	SmoObs;
	struct IfStart IfTest;
	struct Pll  TestPll;
	uint32_t Tim1Count;
	uint32_t Tim1CountBuffer[SampleNumber];
}Test;
struct
{
  PidParameter Id;
	PidParameter Iq;
	PidParameter  Speed;
}
PidTest;
uint32_t TIM11_UpDataCount;
uint32_t Tim1_UpdataCount=0;
#define Vrefint_FactoryDefault  *(uint16_t*)0x1FFF7A2A
void VoltToCurrent(uint16_t Volt,float *I_current)
{
/* When performing operations with float and int types, the compiler will convert both of them to double. */
    *I_current=((((float)Volt*((float)Vrefint_FactoryDefault*3.3f/(float)Vrefint))/4095.0f-1.65f)/4.022f)*50.0f;
	  //*I_current=((((float)Volt*((float)Vrefint_FactoryDefault*3.3/(float)Vrefint))/4095.-1.65)/4.022)*50.;
	  //*I_current=((((float)Volt*3.26f)/4095.0-1.65)/4.022f)*50;
}
//#define U_Offset  1998
//#define V_Offset  1975
//#define W_Offset  1967
struct
{
	int32_t U;
	int32_t V;
	int32_t W;
}Volt_Offset;
void ThreeCurrentCalculate(ThreePhaseComponents Volt ,ThreePhaseComponents* Current)
{
  Current->Component1=((((float)(-Volt.Component1+Volt_Offset.U)*((float)Vrefint_FactoryDefault*3.3f/(float)Vrefint))/4095.0f)/4.022f)*50.0f;
	Current->Component2=((((float)(-Volt.Component2+Volt_Offset.V)*((float)Vrefint_FactoryDefault*3.3f/(float)Vrefint))/4095.0f)/4.022f)*50.0f;
  Current->Component3=((((float)(-Volt.Component3+Volt_Offset.W)*((float)Vrefint_FactoryDefault*3.3f/(float)Vrefint))/4095.0f)/4.022f)*50.0f;
}
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
int uart2_send( const char *pcFormat,...);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
void BlcdPhaseChange(uint16_t uwStep);
void Test_DataShow(void);
void Test_FOCTime(void);
void Test_SearchZphaseMachineZeroPoint(void);
void Motor1Stop(void)
{
		HAL_TIM_PWM_Stop(&htim1,TIM_CHANNEL_1);
		HAL_TIMEx_PWMN_Stop(&htim1,TIM_CHANNEL_1);
		HAL_TIM_PWM_Stop(&htim1,TIM_CHANNEL_2);
		HAL_TIMEx_PWMN_Stop(&htim1,TIM_CHANNEL_2);
		HAL_TIM_PWM_Stop(&htim1,TIM_CHANNEL_3);
		HAL_TIMEx_PWMN_Stop(&htim1,TIM_CHANNEL_3);
}
int fputc(int charx,FILE *f)
{
	ITM_SendChar(charx);
	return charx;
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_TIM1_Init();
  MX_USART2_UART_Init();
  MX_TIM4_Init();
  MX_TIM10_Init();
  MX_ADC1_Init();
  MX_TIM5_Init();
  MX_TIM11_Init();
  /* USER CODE BEGIN 2 */
	/* Test init*/
	PidParameterSetToZero(&PidTest.Id);
	PidTest.Id.Kp=0.682/5;
	PidTest.Id.ki=0.0979/5;
	PidTest.Id.output_up=4;
	PidTest.Id.output_down=-4;
	PidTest.Id.integrate_up=1000;
	PidTest.Id.integrate_down=-1000;
	
	PidParameterSetToZero(&PidTest.Iq);
	PidTest.Iq.Kp=0.682/5;
	PidTest.Iq.ki=0.0979/5;
	PidTest.Iq.output_up=5;
	PidTest.Iq.output_down=-5;
	PidTest.Iq.integrate_up=1000;
	PidTest.Iq.integrate_down=-1000;
	
	
	PidParameterSetToZero(&PidTest.Speed);
	PidTest.Speed.Kp=0.14/5;
	PidTest.Speed.ki=0.07/5;
	PidTest.Speed.output_up=5;
	PidTest.Speed.output_down=-5;
	PidTest.Speed.integrate_up=600;
	PidTest.Speed.integrate_down=-600;
	
	Test.OnePhaseCurrentOffset.Offset_pid.Kp=0.0062;
	Test.OnePhaseCurrentOffset.Offset_pid.ki=0.000089;
	Test.OnePhaseCurrentOffset.Offset_pid.output_up=10;
	Test.OnePhaseCurrentOffset.Offset_pid.output_down=-10;
	Test.OnePhaseCurrentOffset.Offset_pid.integrate_down=-100000;
	Test.OnePhaseCurrentOffset.Offset_pid.integrate_up=100000;
	
	PidParameterSetToZero(&Test.TestPll.PllPid);
	Test.TestPll.PllPid.Kp=14.756;
	Test.TestPll.PllPid.ki=157.75*0.0001f;
	Test.TestPll.PllPid.output_up=2000;
	Test.TestPll.PllPid.output_down=-2000;
	Test.TestPll.PllPid.integrate_up=100000;
	Test.TestPll.PllPid.integrate_down=-100000;
	
	Test.FilterOutput1=0;
	Test.FilterOutput2=0;
	Test.FilterOutput3=0;
	Test.FileterParam1.x1=0;
	Test.FileterParam1.x2=0;
	Test.FileterParam1.y1=0;
	Test.FileterParam1.y2=0;
	
	Test.FileterParam2.x1=0;
	Test.FileterParam2.x2=0;
	Test.FileterParam2.y1=0;
	Test.FileterParam2.y2=0;	
	
	Test.FileterParam3.x1=0;
	Test.FileterParam3.x2=0;
	Test.FileterParam3.y1=0;
	Test.FileterParam3.y2=0;
	FirFilter_init(&Test.Fir1);
	FirFilter_init(&Test.Fir2);
	FirFilter_init(&Test.Fir3);
  memset(&Test.IIR1,0,sizeof(IIR_3OrderParam));
	memset(&Test.IIR2,0,sizeof(IIR_3OrderParam));
  memset(&Test.IIR3,0,sizeof(IIR_3OrderParam));
	memset(&Test.SpeedFilterParam,0,sizeof(IIR_3OrderParam));
	memset(&Test.OnePhaseCurrentOffset.iirParam,0,sizeof(IIR_2OrderParam));
	memset(&Test.SmoObs.BefAlphaFilter.iirCoeffs,0,sizeof(IIR_3OrderParam));
	/* Filter Parameter*/
//#define ia1 -2.3740947f
//#define ia2  1.9293556f
//#define ia3 -0.5320753f

//#define ib0 0.00289819f
//#define ib1 0.00869458f
//#define ib2 0.00869458f
//#define ib3 0.00289819f
	Test.IIRCoeffs_Sample10000_CutOff500.A[0]= -2.3740947f;
	Test.IIRCoeffs_Sample10000_CutOff500.A[1]= 1.9293556f;
	Test.IIRCoeffs_Sample10000_CutOff500.A[2]= -0.5320753f;
	Test.IIRCoeffs_Sample10000_CutOff500.B[0]= 0.00289819f;
	Test.IIRCoeffs_Sample10000_CutOff500.B[0]= 0.00869458f;
	Test.IIRCoeffs_Sample10000_CutOff500.B[0]= 0.00869458f;
	Test.IIRCoeffs_Sample10000_CutOff500.B[0]= 0.00289819f;
	
	Test.IIRCoeffs_Sample500_CutOff100.A[0] = -1.76f;
	Test.IIRCoeffs_Sample500_CutOff100.A[1] =  1.182f;
	Test.IIRCoeffs_Sample500_CutOff100.A[2] = -0.278f;
	Test.IIRCoeffs_Sample500_CutOff100.B[0] = 0.018;
	Test.IIRCoeffs_Sample500_CutOff100.B[1] = 0.0542;
	Test.IIRCoeffs_Sample500_CutOff100.B[2] = 0.0542;
	Test.IIRCoeffs_Sample500_CutOff100.B[3] = 0.018;
	
	Test.OnePhaseCurrentOffset.iirCoeffs.B[0]=0.000000098652210744415034391138633398932f; 
	Test.OnePhaseCurrentOffset.iirCoeffs.B[1]=0.000000197304421488830068782277266797864f;
	Test.OnePhaseCurrentOffset.iirCoeffs.B[2]= 0.000000098652210744415034391138633398932f;

  Test.OnePhaseCurrentOffset.iirCoeffs.A[0]=-1.999111423470795401158284221310168504715f;
	Test.OnePhaseCurrentOffset.iirCoeffs.A[1]= 0.999111818079638447365198317129397764802f;
	
//	Test.SmoObs.BefAlphaFilter.iirCoeffs.B[0]=0.000219606211225362163560678729901098905f;
//	Test.SmoObs.BefAlphaFilter.iirCoeffs.B[1]=0.000658818633676086463576981877565685863f;	
//	Test.SmoObs.BefAlphaFilter.iirCoeffs.B[2]=0.000658818633676086463576981877565685863f; 
//	Test.SmoObs.BefAlphaFilter.iirCoeffs.B[3]=0.000219606211225362163560678729901098905f; 
//	
//	Test.SmoObs.BefAlphaFilter.iirCoeffs.A[0]=-2.748835809214675851563924879883415997028f;
//	Test.SmoObs.BefAlphaFilter.iirCoeffs.A[1]=   2.528231219142559105250711581902578473091f;
//	Test.SmoObs.BefAlphaFilter.iirCoeffs.A[2]=-0.777638560238080422948314662789925932884f;
//	Test.SmoObs.BefBetaFilter=Test.SmoObs.BefAlphaFilter;
	Test.SmoObs.BefAlphaFilter.iirCoeffs.B[0]=0.013359200027856505191281577538120473037f;
	Test.SmoObs.BefAlphaFilter.iirCoeffs.B[1]=0.026718400055713010382563155076240946073f;	
	Test.SmoObs.BefAlphaFilter.iirCoeffs.B[2]=0.013359200027856505191281577538120473037f; 
	
	Test.SmoObs.BefAlphaFilter.iirCoeffs.A[0]=-1.647459981076976776037668059871066361666f;
	Test.SmoObs.BefAlphaFilter.iirCoeffs.A[1]=0.700896781188402595574871156713925302029f;
	Test.SmoObs.BefBetaFilter=Test.SmoObs.BefAlphaFilter;
	
	Test.SmoObs.SpeedFilter.iirCoeffs.B[0]=0.000000244962276374603909619810182887734f;
	Test.SmoObs.SpeedFilter.iirCoeffs.B[1]=0.000000734886829123811781798989752056972f;	
	Test.SmoObs.SpeedFilter.iirCoeffs.B[2]=0.000000734886829123811781798989752056972f; 
	Test.SmoObs.SpeedFilter.iirCoeffs.B[3]=0.000000244962276374603909619810182887734f; 
	
	Test.SmoObs.SpeedFilter.iirCoeffs.A[0]=-2.974867424113647906835922185564413666725f;
	Test.SmoObs.SpeedFilter.iirCoeffs.A[1]= 2.950049679327467977429932943778112530708f;
	Test.SmoObs.SpeedFilter.iirCoeffs.A[2]=-0.975180295515609030232440090912859886885f;

/*parameter init*/
	Test.count=0;
	Test.Flag=0;
	Test.R=0.89f;
	Test.L=0.00062f;
	Test.Flux=0.00838f;
	//Test.Flux=0.00838f*0.892664f;
//
/*fnc point init*/
Motor1.Stop=Motor1Stop;
      __HAL_UART_ENABLE(&huart2);
/* For Hall Sensor */
    __HAL_TIM_ENABLE(&htim4);
    __HAL_TIM_ENABLE_IT(&htim4,TIM_IT_CC1);
    HAL_TIMEx_HallSensor_Start(&htim4);
/* For Task Count*/
		__HAL_TIM_ENABLE(&htim10);
    __HAL_TIM_ENABLE_IT(&htim10,TIM_IT_UPDATE);
    
//    __HAL_TIM_ENABLE_IT(&htim1,TIM_IT_CC4);
//    __HAL_TIM_ENABLE_IT(&htim1,TIM_IT_UPDATE);
 //   HAL_TIM_OC_Start(&htim1,TIM_CHANNEL_4);
/* For Encode Tim5*/
    __HAL_TIM_ENABLE_IT(&htim5,TIM_IT_UPDATE);
    HAL_TIM_Encoder_Start(&htim5,TIM_CHANNEL_ALL);
/* For ADC Inject Mode */
    __HAL_ADC_ENABLE(&hadc1);
		HAL_ADCEx_InjectedStart(&hadc1);
/* For ADC Regular Mode And DMA Mode*/
	 HAL_ADC_Start_DMA(&hadc1,&Vrefint,1);
   // HAL_ADCEx_InjectedStart_IT(&hadc1);
   // HAL_ADCEx_InjectedStart(&hadc1);
/* TIM11 FOR SYSTEM COUNT*/
	__HAL_TIM_ENABLE(&htim11);
	__HAL_TIM_ENABLE_IT(&htim11,TIM_IT_UPDATE);
    uart2_send("init:ok\n");
/* Read Hall Sensor Value For Init Position*/
    HallCount.HallState=4*HAL_GPIO_ReadPin(GPIOD,GPIO_PIN_12)+\
    2*HAL_GPIO_ReadPin(GPIOD,GPIO_PIN_13)+HAL_GPIO_ReadPin(GPIOD,GPIO_PIN_14);
    uart2_send("hall:%d\n",HallCount.HallState);
/* Get the Rotor sector */
//    uint16_t count=0;
//    char order[10]={4,6,2,3,1,5};
//    switch(HallCount.HallState)
//    {
//        case 4:count=0; break;
//        case 6:count=1; break;
//        case 2:count=2; break;
//        case 3:count=3; break;
//        case 1:count=4; break;
//        case 5:count=5; break;
//        default: break;
//    }
//    switch(HallCount.HallState)
//    {
//        
//        case 5:count=1; break;
//        case 4:count=2; break;
//        case 6:count=3; break;
//        case 2:count=4; break;
//        case 3:count=5; break;
//        case 1:count=6; break;
//        default: break;
//    }
/* Park */
    Dq.Component1=0;
    Dq.Component2=0;
    // PWM Mode2  Force Output Low Level
    TIM1->CCR1=0xffff;
    TIM1->CCR2=0xffff;
    TIM1->CCR3=0xffff;
		/*measure three phase volt Offset*/
		HAL_TIM_PWM_Stop(&htim1,TIM_CHANNEL_1);
		HAL_TIMEx_PWMN_Stop(&htim1,TIM_CHANNEL_1);
		HAL_TIM_PWM_Stop(&htim1,TIM_CHANNEL_2);
		HAL_TIMEx_PWMN_Stop(&htim1,TIM_CHANNEL_2);
		HAL_TIM_PWM_Stop(&htim1,TIM_CHANNEL_3);
		HAL_TIMEx_PWMN_Stop(&htim1,TIM_CHANNEL_3);
		Test.count=0;
		Test.Flag=0;
		__HAL_TIM_ENABLE(&htim1);
		__HAL_TIM_CLEAR_IT(&htim1,TIM_IT_UPDATE);
	  __HAL_TIM_ENABLE_IT(&htim1,TIM_IT_UPDATE);
		__HAL_ADC_ENABLE_IT(&hadc1,ADC_IT_JEOC);
				uint32_t C1=0,C2=0,C3=0;
				uart2_send("%d,%d,%d\n",C1,C2,C3);
		while(Test.Flag==0)
		{
		HAL_Delay(1);
		}
		for(uint32_t i=0;i<SampleNumber;i++)
		{
		  C1=C1+Test.OnePhaseVolt1[i];
			C2=C2+Test.OnePhaseVolt2[i];
			C3=C3+Test.OnePhaseVolt3[i];
		}
		__HAL_TIM_DISABLE(&htim1);
	  __HAL_TIM_DISABLE_IT(&htim1,TIM_IT_UPDATE);
		__HAL_ADC_DISABLE_IT(&hadc1,ADC_IT_JEOC);
		Test.count=0;
		Test.Flag=0;
		Volt_Offset.U=C1/SampleNumber;
		Volt_Offset.V=C2/SampleNumber;
		Volt_Offset.W=C3/SampleNumber;
		uart2_send("%d,%d,%d\n",Volt_Offset.U,Volt_Offset.V,Volt_Offset.W);
	
    HAL_TIM_PWM_Start(&htim1,TIM_CHANNEL_1);
    HAL_TIMEx_PWMN_Start(&htim1,TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim1,TIM_CHANNEL_2);
    HAL_TIMEx_PWMN_Start(&htim1,TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim1,TIM_CHANNEL_3);
    HAL_TIMEx_PWMN_Start(&htim1,TIM_CHANNEL_3);
		__HAL_TIM_DISABLE_IT(&htim1,TIM_IT_UPDATE);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
//        HAL_TIM_PWM_Stop(&htim1,TIM_CHANNEL_1);
//        HAL_TIMEx_PWMN_Stop(&htim1,TIM_CHANNEL_1);
//        HAL_TIM_PWM_Stop(&htim1,TIM_CHANNEL_2);
//        HAL_TIMEx_PWMN_Stop(&htim1,TIM_CHANNEL_2);
//        HAL_TIM_PWM_Stop(&htim1,TIM_CHANNEL_3);
//        HAL_TIMEx_PWMN_Stop(&htim1,TIM_CHANNEL_3);
/*Force Rotor Run to 180degree*/
    Dq.Component1=0.7;
    Dq.Component2=0;
    int32_t i=18;
    while(i>=0)
    {
    AlphaBeta=Calculate_InversePark(Dq,i*10);
    Calculate_SVPWM(AlphaBeta,&Tim1_Ccr);
    TIM1->CCR1=(int)(Tim1_Ccr.CCR1*2100*2);
    TIM1->CCR2=(int)(Tim1_Ccr.CCR2*2100*2);
    TIM1->CCR3=(int)(Tim1_Ccr.CCR3*2100*2);
    HAL_Delay(50);
    i--;
    }
    HAL_Delay(300);
/* For TIM1 PWM OUTPUR LOW LEVEL*/
//    TIM1->CCR1=5000;
//    TIM1->CCR2=5000;
//    TIM1->CCR3=5000;
// //   TIM1->PSC=2-1;
/*Set init value */
    Dq.Component1=0;
    Dq.Component2=1.5;
    Theta =0;
//		     TIM5->CNT=0;

		HAL_Delay(100);
    __HAL_ADC_ENABLE_IT(&hadc1,ADC_IT_JEOC);
	  HAL_TIM_PWM_Start(&htim1,TIM_CHANNEL_4);
		TIM1->CCR4=500;
//    uart2_send("Count%d",TIM5->CNT);
//    HAL_Delay(1000);
    TIM10->ARR=2000;
		     TIM5->CNT=0;
				 Tim5EncodeUpDownFlowCount=0;
		__HAL_TIM_CLEAR_IT(&htim1,TIM_IT_UPDATE);
	  __HAL_TIM_ENABLE_IT(&htim1,TIM_IT_UPDATE);
  while (1)
  {
		/* Test ADC Adjust*/ 
//      while(1)
//      {
////          HAL_ADC_Start(&hadc1);
//          uint16_t v1=*(uint16_t*)0x1FFF7A2A;    
//				
////          uart2_send("%d\n",Vrefint_FactoryDefault);
////          uint16_t x2= HAL_ADC_GetValue(&hadc1);
//          uart2_send("%d\n",Vrefint);
//				          HAL_Delay(400);
//				uart2_send("%f\n",(float)((float)v1*3.3f/Vrefint));
//				          HAL_Delay(400);
//      }
		/* For Arm Math Speed Test*/
//  float F1[10];
//	int t[10];
//	int c[10];
//	while(1)
//	{
//		__disable_irq();

//			t[0]= TIM11->CNT;
//			c[0]=TIM11_UpDataCount;
//		
//		  F1[1]=arm_sin_f32(1.5);
//			t[1]= TIM11->CNT;
//			c[1]=TIM11_UpDataCount;
//		
//		  F1[2]=sinf(1.2);
//			t[2]= TIM11->CNT;
//			c[2]=TIM11_UpDataCount;
//		__enable_irq();
//		  F1[3]=arm_sin_f32(1.57);
//		uart2_send("%d,%d\n",t[0],c[0]);
//		uart2_send("%d,%d\n",t[1],c[1]);
//		uart2_send("%d,%d\n",t[2],c[2]);

//		HAL_Delay(1000);
//	}
	/*FOC Time */
//	Test_FOCTime();
/* Search Zphase Machine Zero Point*/
//Test_SearchZphaseMachineZeroPoint();
/* Data Show*/

Test_DataShow();

			if(Test.TargetSpeed<500)
			{
			PidTest.Speed.Kp=0.15;
			PidTest.Speed.ki=0.07;
			PidTest.Speed.output_up=5;
			PidTest.Speed.output_down=-5;
			PidTest.Speed.integrate_up=30;
			PidTest.Speed.integrate_down=-30;
			TIM10->ARR=4000;
			}
			else 
			{
			PidTest.Id.Kp=0.682;
			PidTest.Id.ki=0.0979;
			PidTest.Id.output_up=4;
			PidTest.Id.output_down=-4;
			PidTest.Id.integrate_up=10;
			PidTest.Id.integrate_down=-10;
			
			PidTest.Iq.Kp=0.682;
			PidTest.Iq.ki=0.0979;
			PidTest.Iq.ki=0.0979;
			PidTest.Iq.output_up=5;
			PidTest.Iq.output_down=-5;
			PidTest.Iq.integrate_up=10;
			PidTest.Iq.integrate_down=-10;
			
			PidTest.Speed.Kp=0.14;
			PidTest.Speed.ki=0.07;
			PidTest.Speed.output_up=5;
			PidTest.Speed.output_down=-5;
			PidTest.Speed.integrate_up=60;
			PidTest.Speed.integrate_down=-60;
			TIM10->ARR=2000;
			}
			static int32_t Fcount1=0;
			static int32_t Fcount2=0;
			if(Fcount1>=500)
			{
				Fcount1=0;
				Fcount2++;
//				Fcount2+=5;
				if(Fcount2>360) Fcount2=0;
				Test.TargetSpeed=5+4*arm_sin_f32((float)Fcount2*3.1415926f/180.0f);
				Test.TargetSpeed=Test.TargetSpeed;
				//Test.TargetSpeed=1;
				switch(Fcount2)
				{
					case 1 : Test.TargetSpeed=1;
						break;
					case 2 : Test.TargetSpeed=3;
						break;
					case 3 : Test.TargetSpeed=5;
						break;
					case 4 : Test.TargetSpeed=7;
						break;
					default: Fcount2=0;break;
				}
				Test.TargetSpeed=10;
			}
      if(TaskN.uart_TaskFlag!=0)
      {
        TaskN.uart_TaskFlag=0;
				Fcount1++;
				uart2_send("%f,%f,%f\n",Motor1.Speed,Test.SpeedOutput,Test.TargetSpeed);
#if User_TimAndAdcItCountFlag!=0
				 uart2_send("%d,%d\n",Test.Adc1,Test.Tim1);
#endif
      }
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage 
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);
  /** Initializes the CPU, AHB and APB busses clocks 
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 168;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }
  /** Initializes the CPU, AHB and APB busses clocks 
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
	static int C1;
    if(GPIO_Pin==GPIO_PIN_1)
    {
//			C1=TIM5->CNT;
//			  uart2_send("%d\n",C1);
       // uart2_send("%f\n",Test.Theta);
			TIM5->CNT=391;
    }
}
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if(htim->Instance==TIM1)
    {
			static float Theta1=0,cl=0;
    //if((((TIM1->CR1)>>4)&0x1)==0)
    {
			Test.Tim1Count++;
			if(Test.IfTest.Theta<360)
			{
			Test.IfTest.Theta=Test.IfTest.Theta+1.44f;
			}
			else
			{
				Test.IfTest.Theta=0;
			}
//			if(Test.SpeedCount>20)
//			{
//				Test.SpeedCount=0;
//				Theta1=Theta1+1;
//				if(Theta1>1000) 
//				{
//					Theta1=0;
//					cl=-cl;
//				}
//				static TwoPhaseComponents A2,A3;
//				//cl=arm_sin_f32((Theta1/360.0f)*6.28);
//				Test.TargetSpeed=10;
//				PidCalculate(&PidTest.Speed,Motor1.Speed,Test.TargetSpeed);
////				A2.Component1=0;
////				A2.Component2=PidTest.Speed.output;
////        AlphaBeta=Calculate_InversePark(A2,Theta);
////        Calculate_SVPWM(AlphaBeta,&Tim1_Ccr);
////        TIM1->CCR3=(int)(Tim1_Ccr.CCR3*2100*2);
////        TIM1->CCR2=(int)(Tim1_Ccr.CCR2*2100*2);
////        TIM1->CCR1=(int)(Tim1_Ccr.CCR1*2100*2);
//			}
//			else 
//			{
//								Test.SpeedCount++;

//			}
			
			 			Test.Tim1++;

#if User_TimAndAdcItCountFlag!=0
			Test.Tim1++;
#endif
////			  uint16_t  i=(((TIM1->CR1)>>4)&0x1);
////			Tim1_UpdataCount=Tim1_UpdataCount+i;
//				U=ADC1->JDR1;
//        V=ADC1->JDR2;
//        W=ADC1->JDR3;
//				c1=TIM1->CNT;
//			   
//			 // uart2_send("%d\n",c1);
//			
//				Theta=(TIM5->CNT%1000)*360/1000.0f;
//			  //uint16_t f2=TIM1->CNT;
//        AlphaBeta=Calculate_InversePark(Dq,Theta);
//				//uint16_t f3=TIM1->CNT;
//        Calculate_SVPWM(AlphaBeta,&Tim1_Ccr);
//        //uint16_t f4=TIM1->CNT;
//        TIM1->CCR1=(int)(Tim1_Ccr.CCR1*2100*2);
//			  TIM1->CCR2=(int)(Tim1_Ccr.CCR2*2100*2);
//        TIM1->CCR3=(int)(Tim1_Ccr.CCR3*2100*2);
				



			//uart2_send("%d\n",(((TIM1->CR1)>>4)&0x1));

			//uart2_send("%d\n",TIM5->CNT);
			//uint16_t f1=TIM1->CNT;

//			  uint16_t f5=TIM1->CNT;  
//        //  uart2_send("%d,%d\n",TIM5->CNT,Tim5EncodeUpDownFlowCount);
//			//uart2_send("%d,%d,%d,%d,%d\n",f1,f2,f3,f4,f5);
			//uart2_send("%f\n",Theta);
//			
    }
    }
		else if(htim->Instance==TIM5)
    {
        // count up
        if((((TIM5->CR1)>>4)&0x1)==0)
        {
            Tim5EncodeUpDownFlowCount++;
        }
        else
        {
            Tim5EncodeUpDownFlowCount--;
        }
    }
    else if(htim->Instance==TIM10)
    {
			static int32_t last_encoder_count = 0; 
			    int32_t current_encoder_count;
			    int32_t delta_pulses;
			    current_encoder_count = (int32_t)__HAL_TIM_GET_COUNTER(&htim5);

			    delta_pulses = current_encoder_count - last_encoder_count;

			    #define ENCODER_PPR 4000
			    #define ENCODER_PPR_HALF (ENCODER_PPR / 2)

			    if (delta_pulses > ENCODER_PPR_HALF) { 

			        delta_pulses -= ENCODER_PPR;
			    } 
			    else if (delta_pulses < -ENCODER_PPR_HALF) {

			        delta_pulses += ENCODER_PPR;
			    }

			    float speed_rps = (float)delta_pulses * (float)(1000000/TIM10->ARR) / (float)ENCODER_PPR;
			    Motor1.Speed= speed_rps;
			    last_encoder_count = current_encoder_count;
					Test.SpeedOutput=IIR_3Order_Update(&Test.SpeedFilterParam,Test.IIRCoeffs_Sample500_CutOff100,speed_rps);
			    TaskN.uart_TaskFlag = 1;

//			Motor1.TimCountCurrent=TIM5->CNT;
//			Motor1.TimDrillCurrent=Tim5EncodeUpDownFlowCount;
//			Motor1.Speed=(float)(4000*(Motor1.TimDrillCurrent-Motor1.TimDrillLast1)+(Motor1.TimCountCurrent-Motor1.TimCountLast1))/4000.0f*(float)(1000000.0f/(float)TIM10->ARR);
//			Motor1.TimCountLast1=Motor1.TimCountCurrent;
//			Motor1.TimDrillLast1=Motor1.TimDrillCurrent;
////        Theta=Theta+2 ;
////        if(Theta>360) Theta=0;
//        TaskN.uart_TaskFlag=1;
    }

		else if(htim->Instance==TIM11)
		{
		 TIM11_UpDataCount=TIM11_UpDataCount+1;
		}
}

void HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef* hadc)
{
		static float limit =3;
		static float K_SMO=24.0f;
		static float m1,m2,m3,m4;
		static float ObserveSpeed=0;
		static float SmoSwitch=0;
	  static float Amplitude=0;
	  static struct{
		uint32_t count;
		}SwitchTest;
		
    if(hadc->Instance==ADC1)
    {
			if(Test.Flag==0)
			{
				Test.T1[Test.count]=TIM11->CNT;
				Test.C1[Test.count]=TIM11_UpDataCount;
			}				
			Test.Adc1=Test.Adc1+1;

			#if User_TimAndAdcItCountFlag!=0
				Test.Adc1=Test.Adc1+1;
			#endif
        static ThreePhaseComponents Volt,Current,Current_Filter;
				static TwoPhaseComponents A1;
				static TwoPhaseComponents A2,A3;
		    static uint16_t T1,T2;
		    static uint32_t C1,C2;
				T1= TIM11->CNT;
		    C1=TIM11_UpDataCount;
				Volt.Component1=ADC1->JDR1;
				Volt.Component2=ADC1->JDR2;
				Volt.Component3=ADC1->JDR3;
		    ThreeCurrentCalculate(Volt,&Current);
				//Theta=(TIM5->CNT%1000)*360/1000.0f;  
			if(SmoSwitch==0)
			{
				Theta=Test.IfTest.Theta;
			}
			else
			{
				Theta=Test.TestPll.ObseverTheta*360.0f/6.28f;
			}
//			Theta=(TIM5->CNT%1000)*360/1000.0f;  
			if(SwitchTest.count>10000*3)
			{
				arm_sqrt_f32(m1*m1+m2*m2,&Amplitude);
				if(Amplitude>2)
				{
					if((((m4*360.0f/6.28f)-Test.IfTest.Theta)<40)&&(((m4*360.0f/6.28f)-Test.IfTest.Theta)>-40))
					{					
						SmoSwitch=1;
						PidTest.Id.err_total=0;
						PidTest.Iq.err_total=0;
						PidTest.Speed.err_total=0;
					}
				}
		  } 
			else
			{
				SwitchTest.count++;
			}
				Test.FilterOutput1=FilterSecond_update(&Test.FileterParam1,Current.Component1);
				Test.FilterOutput2=FilterSecond_update(&Test.FileterParam2,Current.Component2);
				Test.FilterOutput3=FilterSecond_update(&Test.FileterParam3,Current.Component3);

			  Current_Filter.Component1=Test.FilterOutput1;
				Current_Filter.Component2=Test.FilterOutput2;
				Current_Filter.Component3=Test.FilterOutput3;
				Calculate_Clark(Current_Filter,&A1);
				Calculate_Park(A1,Theta,&A2);
			  A3=A2;
			if(Test.SpeedCount>(10*10))
			{
				Test.SpeedCount=0;

				Test.TargetSpeed=10;
				PidCalculate(&PidTest.Speed,Motor1.Speed,Test.TargetSpeed);
			}
			else 
			{
				Test.SpeedCount++;
			}
			  PidCalculate(&PidTest.Id,A2.Component1,0.0f);
				PidCalculate(&PidTest.Iq,A2.Component2,0.4f);
//			  A2.Component1=PidTest.Id.output-A2.Component2*0.0062f*Motor1.Speed*6.28f;
//				A2.Component2=PidTest.Iq.output+Motor1.Speed*(0.0062f*A2.Component1+0.0059f)*6.28f;

			if(SmoSwitch==0)
			{
				A2.Component1=0;
				A2.Component2=3;
			}
			else
			{
				A2.Component1=PidTest.Id.output;
				A2.Component2=PidTest.Iq.output;
//				A2.Component1=0;
//				A2.Component2=3;
			}
        AlphaBeta=Calculate_InversePark(A2,Theta);
        Calculate_SVPWM(AlphaBeta,&Tim1_Ccr);
        TIM1->CCR3=(int)(Tim1_Ccr.CCR3*4200.0f);
        TIM1->CCR2=(int)(Tim1_Ccr.CCR2*4200.0f);
        TIM1->CCR1=(int)(Tim1_Ccr.CCR1*4200.0f);
/*For Smo Obs*/
				ThreePhaseComponents V1;
				TwoPhaseComponents V2;
				V1.Component1=1.0f-2.0f*Tim1_Ccr.CCR1;
				V1.Component2=1.0f-2.0f*Tim1_Ccr.CCR2;
				V1.Component3=1.0f-2.0f*Tim1_Ccr.CCR3;
				Calculate_Clark(V1,&V2);

				Test.SmoObs.IAlphaObs =Test.SmoObs.IAlphaObs + (V2.Component1*24.0f-Test.R*Test.SmoObs.IAlphaObs-Test.SmoObs.EefAlpha)/Test.L*0.0001f;
				Test.SmoObs.IBetaObs= Test.SmoObs.IBetaObs  + (V2.Component2*24.0f-Test.R*Test.SmoObs.IBetaObs-Test.SmoObs.EefBeta)/Test.L*0.0001f;
				if((Test.SmoObs.IAlphaObs-A1.Component1)>limit)
				{
					Test.SmoObs.EefAlpha=K_SMO;
				}
				else if ((Test.SmoObs.IAlphaObs-A1.Component1)<-limit)
				{
					Test.SmoObs.EefAlpha=-K_SMO;
				}
				else
				{
					 Test.SmoObs.EefAlpha = (K_SMO / limit) *(Test.SmoObs.IAlphaObs-A1.Component1);
				}
				if((Test.SmoObs.IBetaObs-A1.Component2)>limit)
				{
					Test.SmoObs.EefBeta=K_SMO;
				}
				else if ((Test.SmoObs.IBetaObs-A1.Component2)<-limit)
				{
					Test.SmoObs.EefBeta=-K_SMO;
				}
				else
				{
					 Test.SmoObs.EefBeta = (K_SMO / limit) *(Test.SmoObs.IBetaObs-A1.Component2);
				}
				m1=IIR_2Order_Update(&Test.SmoObs.BefAlphaFilter.iirParam,Test.SmoObs.BefAlphaFilter.iirCoeffs,Test.SmoObs.EefAlpha);
				m2=IIR_2Order_Update(&Test.SmoObs.BefBetaFilter.iirParam,Test.SmoObs.BefBetaFilter.iirCoeffs,Test.SmoObs.EefBeta);
//				arm_sqrt_f32(m1*m1+m2*m2,&ObserveSpeed);
//				ObserveSpeed=ObserveSpeed/Test.Flux/6.28f/4.0f;
//				m3=IIR_3Order_Update(&Test.SmoObs.SpeedFilter.iirParam,Test.SmoObs.SpeedFilter.iirCoeffs,ObserveSpeed);
				m4=atan2(-m1,m2);
				
				if(m4<0) m4=m4+6.283f;
//				Test.TestPll.TargetTheta=-m1*arm_cos_f32(Test.TestPll.ObseverTheta);
//				Test.TestPll.CurrentTheta=m2*arm_sin_f32(Test.TestPll.ObseverTheta);
//				Test.TestPll.ObseverSpeed=PidCalculate(&Test.TestPll.PllPid,Test.TestPll.CurrentTheta,Test.TestPll.TargetTheta);
//				Test.TestPll.ObseverTheta=Test.TestPll.ObseverTheta+Test.TestPll.ObseverSpeed*0.0001f;
//				while (Test.TestPll.ObseverTheta >= 6.2831853f) 
//				{
//						Test.TestPll.ObseverTheta -= 6.2831853f;
//				}
//				while (Test.TestPll.ObseverTheta < 0.0f) 
//				{
//						Test.TestPll.ObseverTheta += 6.2831853f;
//				}		
			if(Test.Flag==0)
			{
				static float cc1;
				cc1=(TIM5->CNT%1000)*360/1000.0f;
				Test.ThetaBuffer[Test.count]=cc1;
				Test.OnePhaseVolt1[Test.count]=ADC1->JDR1;
				Test.OnePhaseVolt2[Test.count]=ADC1->JDR2;
				Test.OnePhaseVolt3[Test.count]=ADC1->JDR3;
				Test.CurrentFilter1[Test.count]=Test.FilterOutput1;
				Test.CurrentFilter2[Test.count]=Test.FilterOutput2;
				Test.CurrentFilter3[Test.count]=Test.FilterOutput3;
				Test.OnePhaseCurrent1[Test.count]=Current.Component1;
				Test.OnePhaseCurrent2[Test.count]=Current.Component2;
				Test.OnePhaseCurrent3[Test.count]=Current.Component3;
				Test.Id[Test.count]=A3.Component1;
				Test.Iq[Test.count]=A3.Component2;
				Test.PidId[Test.count]=PidTest.Id.output;
				Test.PidIq[Test.count]=PidTest.Iq.output;
				
				Test.Alpha[Test.count] =A1.Component1;
				Test.Beta[Test.count]=V2.Component2*24;
//				Test.Offset1[Test.count]=Test.SmoObs.IAlphaObs;
//				Test.Offset1[Test.count]=;
				Test.Offset1[Test.count]=V2.Component1*24;
				Test.SmoObs.BefBetaObserve[Test.count]=m2;
				Test.SmoObs.BefAlphaObserve[Test.count]=m1;

				Test.SmoObs.IAlphaObserve[Test.count]=m3;	
				Test.SmoObs.ThetaObserve[Test.count]=m4;
				Test.TargetTheta[Test.count]=Test.IfTest.Theta;
				Test.ObseverTheta[Test.count]=m4;
				Test.SmoObs.ObseverSpeed[Test.count]=m3;
				Test.PllObseverSpeed[Test.count]=Test.TestPll.ObseverSpeed;
				Test.PllObseverTheta[Test.count]=Test.TestPll.ObseverTheta;
				Test.Tim1CountBuffer[Test.count]=Test.Tim1Count;
			  Test.count=Test.count+1;
			  if(Test.count>=SampleNumber)
				{
				Test.Flag=1;
				}
			}
//				c1=TIM1->CNT;
//			  uart2_send("%d\n",c1);

//        U=hadc->Instance->JDR1;
//        V=hadc->Instance->JDR2;
//        W=hadc->Instance->JDR3;
//        U=HAL_ADCEx_InjectedGetValue(&hadc1,ADC_INJECTED_RANK_1);
//        V=HAL_ADCEx_InjectedGetValue(&hadc1,ADC_INJECTED_RANK_2);
//        W=HAL_ADCEx_InjectedGetValue(&hadc1,ADC_INJECTED_RANK_3);
//        c2=TIM1->CNT;

//        uart2_send("c1,e:%d,%d,dir:%d\n",c1,c2-c1,(TIM1->CR1>>4)&0x1);
        //uart2_send("%d,%d,%d\n",U,V,W);

    }
}
void HAL_TIM_OC_DelayElapsedCallback(TIM_HandleTypeDef *htim)
{
    if(htim->Instance==TIM1)
    {
    if(htim->Channel==HAL_TIM_ACTIVE_CHANNEL_4)    
    {
       // uart2_send("%d\n",TIM1->CNT);
    }
    }
}
int uart2_send( const char *pcFormat,...)
{
    va_list args;
    char mid[800];
    uint8_t i=0;
    va_start(args,pcFormat);
    vsnprintf(mid, sizeof(mid), pcFormat, args);
//    sprintf(mid,pcFormat,args);
    va_end(args);
    while(mid[i]!='\0')
    {
        HAL_UART_Transmit(&huart2,(mid+i),1,20);
        i++;
    }
    return 0;
}
/* For That Tim Count Mode Is Up */ 
void BlcdPhaseChange(uint16_t uwStep)
{
    //HAL_TIMEx_HallSensor_Start(&htim4);
    //__HAL_TIM_ENABLE_IT(&htim4,TIM_IT_TRIGGER);
    static unsigned int period=4200+100;
    static const int ARR =400;
    HAL_TIM_PWM_Stop(&htim1,TIM_CHANNEL_1);
    HAL_TIMEx_PWMN_Stop(&htim1,TIM_CHANNEL_1);
    HAL_TIM_PWM_Stop(&htim1,TIM_CHANNEL_2);
    HAL_TIMEx_PWMN_Stop(&htim1,TIM_CHANNEL_2);
    HAL_TIM_PWM_Stop(&htim1,TIM_CHANNEL_3);
    HAL_TIMEx_PWMN_Stop(&htim1,TIM_CHANNEL_3);
    switch (uwStep) { 
    case 1: //B+ C- 
        /* Next step: Step 2 Configuration -------------------------------------- */ 
        HAL_TIM_PWM_Stop(&htim1,TIM_CHANNEL_1);
        HAL_TIMEx_PWMN_Stop(&htim1,TIM_CHANNEL_1);

        htim1.Instance->CCR2=ARR;
        HAL_TIM_PWM_Start(&htim1,TIM_CHANNEL_2);
         /*  Channel3 configuration */ 
        htim1.Instance->CCR3=period;
        HAL_TIMEx_PWMN_Start(&htim1,TIM_CHANNEL_3);
//        uwStep=5; 
        break; 
     case 5: //B+ A- 
         /* Next step: Step 3 Configuration -------------------------------------- */ 
        HAL_TIM_PWM_Stop(&htim1,TIM_CHANNEL_3);
        HAL_TIMEx_PWMN_Stop(&htim1,TIM_CHANNEL_3);

        htim1.Instance->CCR1=period;
        HAL_TIMEx_PWMN_Start(&htim1,TIM_CHANNEL_1);

        htim1.Instance->CCR2=ARR;
        HAL_TIM_PWM_Start(&htim1,TIM_CHANNEL_2);
  
//         uwStep=1; 
         break; 
     case 4: //C+ A- 
         /* Next step: Step 3 Configuration -------------------------------------- */ 
        HAL_TIM_PWM_Stop(&htim1,TIM_CHANNEL_2);
        HAL_TIMEx_PWMN_Stop(&htim1,TIM_CHANNEL_2);

        htim1.Instance->CCR1=period;
        HAL_TIMEx_PWMN_Start(&htim1,TIM_CHANNEL_1);

        htim1.Instance->CCR3=ARR;
        HAL_TIM_PWM_Start(&htim1,TIM_CHANNEL_3);
  
//         uwStep=3; 
         break; 
     case 6: //C+ B- 
         /* Next step: Step 5 Configuration -------------------------------------- */ 
        HAL_TIM_PWM_Stop(&htim1,TIM_CHANNEL_1);
        HAL_TIMEx_PWMN_Stop(&htim1,TIM_CHANNEL_1);

        htim1.Instance->CCR2=period;
        HAL_TIMEx_PWMN_Start(&htim1,TIM_CHANNEL_2);
 
        htim1.Instance->CCR3=ARR;
        HAL_TIM_PWM_Start(&htim1,TIM_CHANNEL_3);
  
//         uwStep=2; 
         break; 
     case 2: //A+ B- 
         /* Next step: Step 6 Configuration -------------------------------------- */ 
        HAL_TIM_PWM_Stop(&htim1,TIM_CHANNEL_3);
        HAL_TIMEx_PWMN_Stop(&htim1,TIM_CHANNEL_3);

        htim1.Instance->CCR1=ARR;
        HAL_TIM_PWM_Start(&htim1,TIM_CHANNEL_1);

        htim1.Instance->CCR2=period;
        HAL_TIMEx_PWMN_Start(&htim1,TIM_CHANNEL_2);
//         uwStep=6; 
         break; 
     case 3: //A+ C- 
         /* Next step: Step 1 Configuration -------------------------------------- */ 
        HAL_TIM_PWM_Stop(&htim1,TIM_CHANNEL_2);
        HAL_TIMEx_PWMN_Stop(&htim1,TIM_CHANNEL_2);

        htim1.Instance->CCR1=ARR;
        HAL_TIM_PWM_Start(&htim1,TIM_CHANNEL_1);

        htim1.Instance->CCR3=period;
        HAL_TIMEx_PWMN_Start(&htim1,TIM_CHANNEL_3);
  
         //uwStep=4; 
         break; 
        default: 
        HAL_TIM_PWM_Stop(&htim1,TIM_CHANNEL_1);
        HAL_TIMEx_PWMN_Stop(&htim1,TIM_CHANNEL_1);
        HAL_TIM_PWM_Stop(&htim1,TIM_CHANNEL_2);
        HAL_TIMEx_PWMN_Stop(&htim1,TIM_CHANNEL_2);
        HAL_TIM_PWM_Stop(&htim1,TIM_CHANNEL_3);
        HAL_TIMEx_PWMN_Stop(&htim1,TIM_CHANNEL_3);
         break; 
     }
}
void Test_DataShow()
{
while(1)
{			
	static ThreePhaseComponents I_total;
  static uint32_t Volt_Average[3];

	//uart2_send("%d\n",Test.Flag);
	if(Test.Flag!=0)
	{	
	  if(Test.count>0)
		{
			Test.count=Test.count-1;
			//uart2_send("%d,%d,%d\n",Test.OnePhaseVolt1[SampleNumber-Test.count],Test.OnePhaseVolt2[SampleNumber-Test.count],Test.OnePhaseVolt3[SampleNumber-Test.count]);
//			  HAL_TIM_PWM_Stop(&htim1,TIM_CHANNEL_1);
//        HAL_TIMEx_PWMN_Stop(&htim1,TIM_CHANNEL_1);
//        HAL_TIM_PWM_Stop(&htim1,TIM_CHANNEL_2);
//        HAL_TIMEx_PWMN_Stop(&htim1,TIM_CHANNEL_2);
//        HAL_TIM_PWM_Stop(&htim1,TIM_CHANNEL_3);
//        HAL_TIMEx_PWMN_Stop(&htim1,TIM_CHANNEL_3);
//			Volt_Average[0]+=Test.OnePhaseVolt1[SampleNumber-Test.count];
//			Volt_Average[1]+=Test.OnePhaseVolt2[SampleNumber-Test.count];
//			Volt_Average[2]+=Test.OnePhaseVolt3[SampleNumber-Test.count];
//			  VoltToCurrent(Test.OnePhaseVolt1[5000-Test.count],&I_Current.U);
//        VoltToCurrent(Test.OnePhaseVolt2[5000-Test.count],&I_Current.V);
//        VoltToCurrent(Test.OnePhaseVolt3[5000-Test.count],&I_Current.W);
//				Test.Volt.Component1=Test.OnePhaseVolt1[SampleNumber-Test.count];
//				Test.Volt.Component2=Test.OnePhaseVolt2[SampleNumber-Test.count];
//				Test.Volt.Component3=Test.OnePhaseVolt3[SampleNumber-Test.count];
//			
//				ThreeCurrentCalculate(Test.Volt,&Test.Current);
//				ThreePhaseComponents UVW;
//				TwoPhaseComponents A1;
//				TwoPhaseComponents A2;
//				//UVW.Component1=-(I_Current.V+I_Current.W);
//				UVW.Component1=I_Current.U;
//				UVW.Component2=I_Current.V;
//				UVW.Component3=-(I_Current.U+I_Current.V);
//				Calculate_Clark(Test.Current,&A1);
//			  //Calculate_Park(AlphaBeta,Theta,&A2);
//				Calculate_Park(A1,Test.ThetaBuffer[SampleNumber-Test.count],&A2);
			
			   //uart2_send("%f,%f,%f,%f\n",A1.Component1,A1.Component2,AlphaBeta.Component1,AlphaBeta.Component2);
			  //uart2_send("%f,%f,%f,%f,%f\n",Test.Current.Component1,Test.Current.Component2,Test.Current.Component3,A2.Component1+4,A2.Component2-4);
				  //uart2_send("%f,%f,%f,%f\n",Test.Current.Component1,Test.Current.Component2,Test.Current.Component3,Motor1.Speed);

				//	uart2_send("%d,%d\n",Test.T1[SampleNumber-Test.count],Test.C1[SampleNumber-Test.count]);
			  //uart2_send("%f,%f,%f,%f\n",Test.OnePhaseCurrent1[SampleNumber-Test.count],Test.OnePhaseCurrent2[SampleNumber-Test.count],Test.OnePhaseCurrent3[SampleNumber-Test.count],Test.ThetaBuffer[SampleNumber-Test.count]/1360.0f);
			  //uart2_send("%f,%f,%f\n",UVW.Component1,UVW.Component2,UVW.Component3);
		    //uart2_send("%f\n",UVW.Component1+UVW.Component2+UVW.Component3);
				//uart2_send("%f,%f,%f\n",A2.Component1,A2.Component2,Motor1.Speed);
				//uart2_send("%f,%f,%f\n",A1.Component1,A1.Component2,Test.ThetaBuffer[SampleNumber-Test.count]/360.0f-5);
				//uart2_send("%f,%f\n",Test.Id[SampleNumber-Test.count],Test.Iq[SampleNumber-Test.count]);

//				uart2_send("%f,%f,%f,%f,%f,%f,%f,%f\n",				\
//				Test.Alpha[SampleNumber-Test.count],Test.SmoObs.IAlphaObserve[SampleNumber-Test.count],\
//				Test.Offset1[SampleNumber-Test.count],Test.SmoObs.BefAlphaObserve[SampleNumber-Test.count],\
//				Test.SmoObs.BefBetaObserve[SampleNumber-Test.count],Motor1.Speed,\
//				Test.SmoObs.ThetaObserve[SampleNumber-Test.count],Test.ThetaBuffer[SampleNumber-Test.count]/360.f*6.28f);

//				uart2_send("%f,%f,%f,%f,%f,%f,%f,%f\n",				\
//				Test.Alpha[SampleNumber-Test.count],Test.SmoObs.IAlphaObserve[SampleNumber-Test.count],\
//				Test.Offset1[SampleNumber-Test.count],Test.SmoObs.BefAlphaObserve[SampleNumber-Test.count],\
//				Test.TargetTheta[SampleNumber-Test.count],Motor1.Speed,\
//				Test.SmoObs.ThetaObserve[SampleNumber-Test.count]*360.0f/6.28f,Test.ThetaBuffer[SampleNumber-Test.count]);

				uart2_send("%f,%f,%f,%f,%f,%f,%f,%f,%f,%d\n",				\
				Test.Id[SampleNumber-Test.count],Test.Iq[SampleNumber-Test.count],Test.SmoObs.IAlphaObserve[SampleNumber-Test.count],\
				Test.SmoObs.BefAlphaObserve[SampleNumber-Test.count],Test.SmoObs.BefBetaObserve[SampleNumber-Test.count],Motor1.Speed,\
				Test.PllObseverSpeed[SampleNumber-Test.count]/6.28f/4.0f,Test.PllObseverTheta[SampleNumber-Test.count],Test.ThetaBuffer[SampleNumber-Test.count],\
				Test.Tim1CountBuffer[SampleNumber-Test.count]
				 );

//			  uart2_send("%f,%f,%f,%f,%f,%f,%f,%f,%f,%f\n",Test.CurrentFilter1[SampleNumber-Test.count],Test.Id[SampleNumber-Test.count],Test.Iq[SampleNumber-Test.count],\
//				Test.PidId[SampleNumber-Test.count],Test.PidIq[SampleNumber-Test.count],Motor1.Speed,\
//				Test.SmoObs.ObseverSpeed[SampleNumber-Test.count],PidTest.Speed.output,\
//				Test.PllObseverSpeed[SampleNumber-Test.count],Test.PllObseverTheta[SampleNumber-Test.count]);
//				I_total.Component1+=Test.Current.Component1;
//				I_total.Component2+=Test.Current.Component2;
//				I_total.Component3+=Test.Current.Component3;
				//uart2_send("%f,%f,%f\n",Test.OnePhaseCurrent1[SampleNumber-Test.count],Test.OnePhaseCurrent2[SampleNumber-Test.count],Test.OnePhaseCurrent3[SampleNumber-Test.count]);
				//uart2_send("%f,%f,%f\n",Test.CurrentFilter1[SampleNumber-Test.count],Test.CurrentFilter2[SampleNumber-Test.count],Test.CurrentFilter3[SampleNumber-Test.count]);
		  //uart2_send("%f,%f,%f,%f,%f,%f,%f\n",Test.CurrentFilter1[SampleNumber-Test.count],Test.CurrentFilter2[SampleNumber-Test.count],Test.CurrentFilter3[SampleNumber-Test.count],Test.OnePhaseCurrent1[SampleNumber-Test.count]-4,Test.OnePhaseCurrent2[SampleNumber-Test.count]-4,Test.OnePhaseCurrent3[SampleNumber-Test.count]-4,Motor1.Speed);
		 //uart2_send("%f,%f,%f,%f,%f,%f,%f,%f\n",Test.CurrentFilter1[SampleNumber-Test.count],Test.CurrentFilter2[SampleNumber-Test.count],Test.CurrentFilter3[SampleNumber-Test.count],Motor1.Speed,Test.SpeedOutput,PidTest.Id.output,PidTest.Iq.output,PidTest.Speed.output);
			//uart2_send("%f,%f,%f\n",Test.Beta[SampleNumber-Test.count],Test.Offset1[SampleNumber-Test.count],Motor1.Speed);
		}
		else 
		{
		Test.Flag=0;Test.count=0;
		
//			uart2_send("%d,%d,%d\n",Volt_Average[0],Volt_Average[1],Volt_Average[2]);
//			Volt_Average[0]=0;
//			Volt_Average[1]=0;
//			Volt_Average[2]=0;
//		uart2_send("%f,%f,%f\n",I_total.Component1/(float)SampleNumber,I_total.Component2/(float)SampleNumber,I_total.Component3/(float)SampleNumber);
//			I_total.Component1=0;
//			I_total.Component2=0;
//			I_total.Component3=0;
		
		}
	}
//	HAL_Delay(1);
}
}
void Test_FOCTime()
{
				HAL_TIM_PWM_Stop(&htim1,TIM_CHANNEL_1);
				HAL_TIMEx_PWMN_Stop(&htim1,TIM_CHANNEL_1);
				HAL_TIM_PWM_Stop(&htim1,TIM_CHANNEL_2);
				HAL_TIMEx_PWMN_Stop(&htim1,TIM_CHANNEL_2);
				HAL_TIM_PWM_Stop(&htim1,TIM_CHANNEL_3);
				HAL_TIMEx_PWMN_Stop(&htim1,TIM_CHANNEL_3);
				
				__HAL_TIM_DISABLE_IT(&htim1,TIM_IT_UPDATE);
				__HAL_TIM_DISABLE_IT(&htim10,TIM_IT_UPDATE);

	//    HAL_NVIC_DisableIRQ(TIM1_IRQn);
		HAL_NVIC_DisableIRQ(TIM4_IRQn);
		HAL_NVIC_DisableIRQ(TIM5_IRQn);
	//    HAL_NVIC_DisableIRQ(TIM10_IRQn);

	while(1)
	{
				ThreePhaseComponents UVW,Volt;
				TwoPhaseComponents A1;
				TwoPhaseComponents A2;
				uint16_t T1,T2;
				uint32_t C1,C2;
				T1= TIM11->CNT;
				C1=TIM11_UpDataCount;
		Volt.Component1=2000;
		Volt.Component2=3000;
		Volt.Component3=4000;
	//		    VoltToCurrent(U,&I_Current.U);
	//        VoltToCurrent(V,&I_Current.V);
	//        VoltToCurrent(W,&I_Current.W);
				ThreeCurrentCalculate(Volt,&UVW);
	//				Theta=(TIM5->CNT%1000)*360/1000.0f;  
	//				UVW.Component1=-(I_Current.V+I_Current.W);
	//				UVW.Component2=I_Current.V;
	//				UVW.Component3=I_Current.W;
		
				Calculate_Clark(UVW,&A1);
				Calculate_Park(A1,Theta,&A2);
				AlphaBeta=Calculate_InversePark(Dq,Theta);
				Calculate_SVPWM(AlphaBeta,&Tim1_Ccr);
				TIM1->CCR3=(int)(Tim1_Ccr.CCR3*2100*2);
				TIM1->CCR2=(int)(Tim1_Ccr.CCR2*2100*2);
				TIM1->CCR1=(int)(Tim1_Ccr.CCR1*2100*2);
				T2= TIM11->CNT;
				C2=TIM11_UpDataCount;
				uart2_send("T1;%d,%d\nT2:%d,%d\n",T1,C1,T2,C2);
				//uart2_send("%d,%d,%d\n",U,V,W);
		
				HAL_Delay(1000);
	}
}
void Test_SearchZphaseMachineZeroPoint()
{
__HAL_TIM_DISABLE_IT(&htim1,TIM_IT_UPDATE);
	while(1)
	{
//		static TwoPhaseComponents TestDq,TestAlpahBeta;
		static CCRN TestCCR;
//		TestDq.Component1=0.4;
//		TestDq.Component2=0;
//		if(Test.Theta>360) {Test.Theta=0;}
//		else {Test.Theta=Test.Theta+0.1;}
//		Test.Theta=0;
//		TestAlpahBeta=Calculate_InversePark(TestDq,Test.Theta);
//		Calculate_SVPWM(TestAlpahBeta,&TestCCR); 

		static unsigned int period=4200+100;
    static  int ARR =2000;
    HAL_TIM_PWM_Stop(&htim1,TIM_CHANNEL_1);
    HAL_TIMEx_PWMN_Stop(&htim1,TIM_CHANNEL_1);
    HAL_TIM_PWM_Stop(&htim1,TIM_CHANNEL_2);
    HAL_TIMEx_PWMN_Stop(&htim1,TIM_CHANNEL_2);
    HAL_TIM_PWM_Stop(&htim1,TIM_CHANNEL_3);
    HAL_TIMEx_PWMN_Stop(&htim1,TIM_CHANNEL_3);

        htim1.Instance->CCR1=0;
        HAL_TIMEx_PWMN_Start(&htim1,TIM_CHANNEL_1);
				//HAL_TIM_PWM_Start(&htim1,TIM_CHANNEL_1);
        htim1.Instance->CCR2=ARR;
        HAL_TIM_PWM_Start(&htim1,TIM_CHANNEL_2);
				HAL_TIMEx_PWMN_Start(&htim1,TIM_CHANNEL_2);
		//		TIM1->CCR3=(int)(TestCCR.CCR3*2100*2);
//		TIM1->CCR2=(int)(TestCCR.CCR2*2100*2);
//		TIM1->CCR1=(int)(TestCCR.CCR1*2100*2);
		HAL_Delay(4000);
		TIM5->CNT=0;
		
        HAL_TIM_PWM_Stop(&htim1,TIM_CHANNEL_1);
        HAL_TIMEx_PWMN_Stop(&htim1,TIM_CHANNEL_1);
        HAL_TIM_PWM_Stop(&htim1,TIM_CHANNEL_2);
        HAL_TIMEx_PWMN_Stop(&htim1,TIM_CHANNEL_2);
        HAL_TIM_PWM_Stop(&htim1,TIM_CHANNEL_3);
        HAL_TIMEx_PWMN_Stop(&htim1,TIM_CHANNEL_3);
		uart2_send("init:%d",TIM5->CNT);
		break;
	}

//        HAL_TIM_PWM_Stop(&htim1,TIM_CHANNEL_1);
//        HAL_TIMEx_PWMN_Stop(&htim1,TIM_CHANNEL_1);
//        HAL_TIM_PWM_Stop(&htim1,TIM_CHANNEL_2);
//        HAL_TIMEx_PWMN_Stop(&htim1,TIM_CHANNEL_2);
//        HAL_TIM_PWM_Stop(&htim1,TIM_CHANNEL_3);
//        HAL_TIMEx_PWMN_Stop(&htim1,TIM_CHANNEL_3);
		while(1)
	{
		HAL_Delay(10);
	}
while(1)
{
uart2_send("%f,%f\n",AlphaBeta.Component1,AlphaBeta.Component2);
}

}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */

  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{ 
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     tex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/

/*
 * Copyright (c) 2021, Texas Instruments Incorporated
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * *  Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 *
 * *  Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * *  Neither the name of Texas Instruments Incorporated nor the names of
 *    its contributors may be used to endorse or promote products derived
 *    from this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
 * THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
 * PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR
 * CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
 * EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
 * PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS;
 * OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
 * WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR
 * OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE,
 * EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */
#include "board.h"
#include "line.h"
#include "motor.h"


volatile uint8_t Flag_Stop = 0;// 停车标志
int target_left =BASE_SPEED;
int target_right=BASE_SPEED; //传入轮子的速度
int addspeed = 0;            //添加的速度
int i,time;
int32_t encoderA_cnt,PWMA,encoderB_cnt,PWMB;
int key_mode1;               //模式1 对应循迹转圈 1 2 3 4 5 20s    0停止1开始
int key_mode2;               //模式2 对应云台定位置转动   0停止1开始
int key_cycle1 = 0;          //转动圈数1  0停止1开始使用
int key_cycle2 = 0;          //转动圈数2  0停止1开始使用
int key_cycle3 = 0;          //转动圈数3  0停止1开始使用
int key_cycle4 = 0;          //转动圈数4  0停止1开始使用
int key_cycle5 = 0;          //转动圈数5  0停止1开始使用
int STBY = 0;                //STBY使能引脚
int cycle_complete = 0;      //转圈结束标志位，0就是不结束，1就结束
static uint16_t white_line_duration = 0; // 全压白线的持续计数
uint8_t car_state = 0;       // 0=直行循迹，1=识别路口需转弯 2= 拐直角 3圈数未到停车  4调整圈数
uint8_t crossing = 0;        //记录转弯数
uint8_t cycle = 0;           //记录圈数
const uint16_t WHITE_LINE_THRESHOLD = 5; // 阈值：10×30ms=400ms（可根据实际调整）
int main(void)
{
    SYSCFG_DL_init();
	DL_Timer_startCounter(PWM_0_INST);
	NVIC_ClearPendingIRQ(ENCODERA_INT_IRQN);
    NVIC_ClearPendingIRQ(ENCODERB_INT_IRQN);
	NVIC_EnableIRQ(ENCODERA_INT_IRQN);
    NVIC_EnableIRQ(ENCODERB_INT_IRQN);
	NVIC_ClearPendingIRQ(TIMER_0_INST_INT_IRQN);
	NVIC_EnableIRQ(TIMER_0_INST_INT_IRQN);
	 Motor_PID_Init();

    while (1) 
    {
if(DL_GPIO_readPins(STBY_PORT, STBY_STBY_CONTROL_PIN) > 0)//STBY使能io，只有按下这个，小车车轮才会开始转
{
     STBY = 1;
	DL_GPIO_setPins(STBY_REAL_PORT, STBY_REAL_stby_really_PIN);
	if(DL_GPIO_readPins(STBY_PORT, STBY_STBY_CONTROL_PIN) == 0)
	{
		DL_GPIO_clearPins(STBY_REAL_PORT, STBY_REAL_stby_really_PIN);
     STBY = 0;
	}
}
if(DL_GPIO_readPins(KEY_CYCLE_PORT, KEY_CYCLE_key_cycle1_PIN)>0)//一圈标志位 按下就是跑一圈
{
    key_cycle1 = 1;
	  cycle = 1;
}
if(DL_GPIO_readPins(KEY_CYCLE_PORT, KEY_CYCLE_key_cycle2_PIN)>0)//两圈标志位 按下就是跑两圈
{
    key_cycle2 = 1;
	  cycle = 2;
}
if(DL_GPIO_readPins(KEY_CYCLE_PORT, KEY_CYCLE_key_cycle3_PIN)>0)//三圈圈标志位 按下就是跑三圈
{
    key_cycle3 = 1;
	  cycle = 3;
}
if(DL_GPIO_readPins(KEY_CYCLE_PORT, KEY_CYCLE_key_cycle4_PIN)>0)//四圈标志位 按下就是跑四圈
{
    key_cycle4 = 1;
	  cycle = 4;
}
if(DL_GPIO_readPins(KEY_CYCLE_PORT, KEY_CYCLE_key_cycle5_PIN)>0)//五圈标志位 按下就是跑五圈
{
    key_cycle5 = 1;
	  cycle = 5;
}
   }
}
void TIMER_0_INST_IRQHandler(void) {
    if(DL_TimerA_getPendingInterrupt(TIMER_0_INST)) {
			
			  if(DL_TIMER_IIDX_ZERO) {
					
			if(key_cycle1 == 1||key_cycle2 == 1||key_cycle3 == 1||key_cycle4 == 1||key_cycle5 == 1)
			{
				if(STBY && cycle > 0)   //双重保险
				{
				//循迹 的调用
        complex_track();
        target_left = BASE_SPEED - addspeed ;
				target_right = BASE_SPEED + addspeed ;  //此时循迹功能改变了目标速度
      static uint8_t is_turning = 0;
			//判断是不是全部压过黑线，如果全部没压住黑线（红灯全亮）就转弯（逆时针）
			uint8_t all_white = (DL_GPIO_readPins(sensor_line_1_PORT, sensor_line_1_PIN)==0)&&(DL_GPIO_readPins(sensor_line_2_PORT, sensor_line_2_PIN)==0)&&(DL_GPIO_readPins(sensor_line_3_PORT, sensor_line_3_PIN)==0)&&(DL_GPIO_readPins(sensor_line_4_PORT, sensor_line_4_PIN)==0)&&(DL_GPIO_readPins(sensor_line_5_PORT, sensor_line_5_PIN)==0)
				&&(DL_GPIO_readPins(sensor_line_6_PORT, sensor_line_6_PIN)==0)&&(DL_GPIO_readPins(sensor_line_7_PORT, sensor_line_7_PIN)==0)&&(DL_GPIO_readPins(sensor_line_8_PORT, sensor_line_8_PIN)==0);
//			if(all_white)
//			{
//				if(is_turning == 0)
//				{
//				//执行转弯逆时针逻辑
//			target_left = 25;     //改变速度
//			target_right = 0;
//		
//				crossing++;         //拐弯点加一 用来判断圈数的重要因数
//				is_turning = 1;     // 标记“正在转弯”  
//				}
//				else if(is_turning == 1)
//				{
//				target_left = 20;     //改变速度
//			target_right = 0;
//				}
//			}else{
//				is_turning = 0; // 离开全白线，清除标记 
//				}
			
				        if(all_white) {  
                        white_line_duration++; 
                    } else {  
                        white_line_duration = 0; 
                        is_turning = 0; 
                    }

                    // 3. 只有持续时间超过阈值，且未开始转弯，才触发初始转弯
                    if(white_line_duration >= WHITE_LINE_THRESHOLD && is_turning == 0) {  
                        // 初始转弯：速度稍快（25）
                        target_left = 23;     
                        target_right = 0;  
                        crossing++;         // 仅计数一次  
                        is_turning = 1;     // 标记“正在转弯”  
                        white_line_duration = 0; // 重置计时，避免重复触发  
                    }

                    // 4. 持续转弯阶段：速度稍慢（20），直到离开全白线
                    if(is_turning == 1) {  
                        target_left = 22;     
                        target_right = 0;  
                    }
                    
			if(crossing > cycle*4)//正方形黑线区域，转一圈拐弯四次
			{
			cycle_complete = 1;
				//printf("cycle_complete was 111111\r\n");
			}
			//若是cycle_complete置1了，就别走了
			if(cycle_complete)
			{
				key_cycle1 = 0;
				key_cycle2 = 0;
				key_cycle3 = 0;
				key_cycle4 = 0;
				key_cycle5 = 0;
				 cycle = 0;
			while(1)
			{
			Set_PWM(0, 0); //死循环，让车停下来
				return;
			//	printf("stop\r\n");
				
			}
		}
        // ====================== 3. 电机PID（速度环）：根据目标速度计算PWM ======================
// 读取编码器反馈（10ms内的脉冲数，代表实际速度）
        int encoderA_cnt = Get_Encoder_countA;
        int encoderB_cnt = -Get_Encoder_countB;
        Get_Encoder_countA = 0; // 清零计数，准备下一次采样
        Get_Encoder_countB = 0;
        // 左电机速度PID计算（目标速度→实际速度）
        int pwmA = Velocity_A(target_left, encoderA_cnt);
        // 右电机速度PID计算
        int pwmB = Velocity_B(target_right, encoderB_cnt);
        // ====================== 4. PWM限幅与输出 ======================
        pwmA = limit_PWM(pwmA, -3000, 3000); // 匹配电机驱动范围
        pwmB = limit_PWM(pwmB, -3000, 3000);
	    	pwmB+=25;
        Set_PWM(pwmA, pwmB);

//printf("%d,%d,%d,%d,%d,%d\r\n",target_left, target_right, encoderA_cnt ,encoderB_cnt ,ControlVelocityA, ControlVelocityB);

	}
}
				}
	}
}


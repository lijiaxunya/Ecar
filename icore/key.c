//#include "key.h"
//key_str key[2];
//uint8_t i;
//void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
//{
//	if(htim->Instance==TIM4)
//	{
//		key[0].key_now=HAL_GPIO_ReadPin(GPIOA,GPIO_PIN_7);
//		key[1].key_now=HAL_GPIO_ReadPin(GPIOA,GPIO_PIN_12);
//		
//		for(i=0;i<=1;i++)
//		{
//		  if(key[i].key_sta==0)
//			{
//				if(key[i].key_now==0)
//				{
//					key[i].key_sta=1;
//					break;
//				}
//			}
//			if(key[i].key_sta==1)
//			{
//				if(key[i].key_now==0)
//				{
//					key[i].key_sta=2;
//					key[i].key_flag=1;
//					
//					break;
//				}
//				else{key[i].key_sta=0;break;}
//			}
//			if(key[i].key_sta==2)
//			
//			{
//				if(key[i].key_now==1)
//				{	key[i].key_sta=0;break;}}//判断按钮是否按键松下
//				
//			}
//		   
//		}
//	}
	






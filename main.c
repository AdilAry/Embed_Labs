/*This is modbus RTU Function code 04 testing implementation.
 * DHT22 connected to PA6 (D12)
Liyuan*/
/* Includes */

#include "stm32l1xx.h"
#define HSI_VALUE    ((uint32_t)16000000)
#include "nucleo152start.h"
#include <stdio.h>
#include <stdlib.h>

#define SLAVE_ADDR 0x01
#define FUNCTION_CODE 0x04
#define NUM_REGISTERS 2
#define RESPONSE_BYTE_COUNT (NUM_REGISTERS*2) // 2 bytes per register
#define MAX_REGISTERS 10
#define START_ADDR 0x00

void USART1_write(char data);
void USART1_Init(void);
char USART1_read();

void delay_Ms(int delay);
void delay_us(unsigned long delay);
void delay_Us(int delay);

unsigned short int CRC16(char *nData, unsigned short int wLength);
void extract_registers_info(unsigned char* received_frame, unsigned short int* reg_addr, unsigned short int* reg_quantity);
void response_frame_constructor(int *sensor_value);
void wrong_slave_address(void);

void read_dht22_humidity_and_temperature(int *hum, int *temp);
extern int sensor_value[NUM_REGISTERS] = {0};
char mFlag = 0;

/**
**===========================================================================
**
**  Abstract: main program
**
**===========================================================================
*/
int main(void) {
	__disable_irq();
	USART1_Init();

	/* Configure the system clock to 32 MHz and update SystemCoreClock */
	SetSysClock();
	SystemCoreClockUpdate();

	USART1->CR1 |= 0x0020;			//enable RX interrupt
	NVIC_EnableIRQ(USART1_IRQn); 	//enable interrupt in NVIC
	__enable_irq();

	//Set pin PA5 for LED
	RCC->AHBENR |= 1;				//enable GPIOA clock
	GPIOA->MODER&=~0x00000C00;		//clear pin mode
	GPIOA->MODER|=0x00000400;		//set pin PA5 to output model

	unsigned char received_frame[8] = {0};

    while(1)
    {
    	switch (mFlag) {
            case 0:
                for (int k = 0; k < 8;k++)
                {
                    received_frame[k] = '0';
                }
                break;

    		case 1:
    			received_frame[0] = SLAVE_ADDR;
    			for (int i = 1; i < 8; i++)
				{
					received_frame[i] = USART1_read();
				}

				unsigned short int CRC_cal_received = CRC16 ((char *)received_frame,6);
				unsigned char crc_low = CRC_cal_received & 0xFF;
				unsigned char crc_high = CRC_cal_received >> 8;

				delay_Ms(40);
				if((crc_high == received_frame[7]) && (crc_low == received_frame[6]))
				{
					unsigned short int reg_addr[MAX_REGISTERS] = {0};
					unsigned short int reg_quantity = 0;
					extract_registers_info(received_frame, reg_addr, &reg_quantity);

					if (reg_quantity != 0)
					{
                        int meas[NUM_REGISTERS] = {0};
                        read_dht22_humidity_and_temperature(&meas[1], &meas[0]);
                        for (char i = START_ADDR; i < NUM_REGISTERS; i++)
                        {
                            sensor_value[i] = meas[i];
                        }

						response_frame_constructor(sensor_value);
					}
					else
					{
						//error handler
					}
    		  	}
				mFlag=0;
				USART1->CR1 |= 0x0020;			//enable RX interrupt
				break;

    		  	case 2:
    		  		wrong_slave_address();

    		  		break;
    		  	}
    }
    return 0;
}

void extract_registers_info(unsigned char* received_frame, unsigned short int* reg_addr, unsigned short int* reg_quantity) {
    unsigned short int start_addr = (received_frame[2] << 8) | received_frame[3];
    *reg_quantity = (received_frame[4] << 8) | received_frame[5];

    if (*reg_quantity > MAX_REGISTERS) {
        // Handle error

    }

    for (int i = 0; i < *reg_quantity; i++)
    {
        reg_addr[i] = start_addr + i;
    }
}

void wrong_slave_address(void)
{
	   USART1->CR1 &= ~0x00000004;		//RE bit. p739-740. Disable receiver
	   delay_Ms(10); 					//time=1/9600 x 10 bits x 7 byte = 7,29 ms
	   USART1->CR1 |= 0x00000004;		//RE bit. p739-740. Enable receiver
	   USART1->CR1 |= 0x0020;			//enable RX interrupt
	   mFlag=0;
}


void response_frame_constructor(int *sensor_value)
{
	//PA5 led ON, transmiting mode activated
	//RE/DE control for MAX3485 from PA5(NEED TO CONNECT! NOT D2)
	GPIOA->ODR |= 0x20;

	unsigned char response_length = RESPONSE_BYTE_COUNT + 5;
	unsigned char response_frame[RESPONSE_BYTE_COUNT + 5] = {0};

    response_frame[0] = SLAVE_ADDR;
    response_frame[1] = FUNCTION_CODE;
    response_frame[2] = RESPONSE_BYTE_COUNT;

    // Each register has data first high-byte and then low byte
    for(char i = 0; i < NUM_REGISTERS ; i++)
    {
        // Update high byte for sensor
    	unsigned char data_hi = (sensor_value[i] >> 8) & 0xFF;
        // Update low byte for sensor
    	unsigned char data_lo = sensor_value[i] & 0xFF;

        response_frame[2*i+3] = data_hi;
        response_frame[2*i+4] = data_lo;
    }


	unsigned short int CRC_calc_response = 0;

	CRC_calc_response = CRC16((char*)response_frame, (response_length-2));
    response_frame[response_length - 2] = CRC_calc_response & 0xFF; // Low byte of CRC
    response_frame[response_length - 1] = (CRC_calc_response >> 8) & 0xFF; // High byte of CRC

	for (int i = 0; i < response_length+2; ++i) {//2 stop bit if no parity according to protocol

		USART1_write(response_frame[i]);
	}



	//LED off, receiving mode activated.
	GPIOA->ODR&=~0x20;

}

void USART1_Init(void)
{
	RCC->APB2ENR|=(1<<14);	 	//set bit 14 (USART1 EN) p.156
	RCC->AHBENR|=0x00000001; 	//enable GPIOA port clock bit 0 (GPIOA EN)
	GPIOA->AFR[1]=0x00000700;	//GPIOx_AFRL p.189,AF7 p.177
	GPIOA->AFR[1]|=0x00000070;	//GPIOx_AFRL p.189,AF7 p.177
	GPIOA->MODER|=0x00080000; 	//MODER2=PA9(TX)D8 to mode 10=alternate function mode. p184
	GPIOA->MODER|=0x00200000; 	//MODER2=PA10(RX)D2 to mode 10=alternate function mode. p184

	USART1->BRR = 0x00000D05;	//9600 BAUD and crystal 32MHz. p710, D05
	USART1->CR1 = 0x00000008;	//TE bit. p739-740. Enable transmit
	USART1->CR1 |= 0x00000004;	//RE bit. p739-740. Enable receiver
	USART1->CR1 |= 0x00002000;	//UE bit. p739-740. Uart enable
}

void USART1_write(char data)
{
	//wait while TX buffer is empty
	while(!(USART1->SR&0x0080)){} 	//TXE: Transmit data register empty. p736-737
		USART1->DR=(data);			//p739
}

char USART1_read()
{
	char data=0;
									//wait while RX buffer is data is ready to be read
	while(!(USART1->SR&0x0020)){} 	//Bit 5 RXNE: Read data register not empty
		data=USART1->DR;			//p739
		return data;
}

void delay_Ms(int delay)
{
	int i=0;
	for(; delay>0;delay--)
		for(i=0;i<2460;i++); //measured with oscilloscope
}

void delay_Us(int delay)
{
	for(int i=0;i<(delay*2);i++) //accurate range 10us-100us
	{
		asm("mov r0,r0");
	}
}

void delay_us(unsigned long delay)
{
	unsigned long i=0;
	RCC->APB2ENR|=(1<<4); 	//TIM11EN: Timer 11 clock enable. p160
	TIM11->PSC=1; 		//32 000 000 MHz / 32 = 1 000 000 Hz. p435
	TIM11->ARR=1;	 		//TIM11 counter. 1 000 000 Hz / 1000 = 1000 Hz ~ 1ms. p435
	TIM11->CNT=0;			//counter start value = 0
	TIM11->CR1=1; 			//TIM11 Counter enabled. p421

	  while(i<delay)
	  {
		  while(!((TIM11->SR)&1)){} //Update interrupt flag. p427
		  i++;
		  TIM11->SR &= ~1; 	//flag cleared. p427
		  TIM11->CNT=0;	  	//counter start value = 0
	  }
	  TIM11->CR1=0; 		//TIM11 Counter disabled. p421
}

//Check slave address is correct, give value to mFlag
void USART1_IRQHandler(void)
{
	char received_slave_address=0;

	if(USART1->SR & 0x0020) 		//if data available in DR register. p737
	{
		received_slave_address=USART1->DR;
	}
	if(received_slave_address==SLAVE_ADDR) //if we have right address
	{
		mFlag=1;

	}
	else
	{
		mFlag=2;


	}
	USART1->CR1 &= ~0x0020;			//disable RX interrupt

}

unsigned short int CRC16 (char *nData,unsigned short int wLength)
{
static const unsigned short int wCRCTable[] = {
0X0000, 0XC0C1, 0XC181, 0X0140, 0XC301, 0X03C0, 0X0280, 0XC241,
0XC601, 0X06C0, 0X0780, 0XC741, 0X0500, 0XC5C1, 0XC481, 0X0440,
0XCC01, 0X0CC0, 0X0D80, 0XCD41, 0X0F00, 0XCFC1, 0XCE81, 0X0E40,
0X0A00, 0XCAC1, 0XCB81, 0X0B40, 0XC901, 0X09C0, 0X0880, 0XC841,
0XD801, 0X18C0, 0X1980, 0XD941, 0X1B00, 0XDBC1, 0XDA81, 0X1A40,
0X1E00, 0XDEC1, 0XDF81, 0X1F40, 0XDD01, 0X1DC0, 0X1C80, 0XDC41,
0X1400, 0XD4C1, 0XD581, 0X1540, 0XD701, 0X17C0, 0X1680, 0XD641,
0XD201, 0X12C0, 0X1380, 0XD341, 0X1100, 0XD1C1, 0XD081, 0X1040,
0XF001, 0X30C0, 0X3180, 0XF141, 0X3300, 0XF3C1, 0XF281, 0X3240,
0X3600, 0XF6C1, 0XF781, 0X3740, 0XF501, 0X35C0, 0X3480, 0XF441,
0X3C00, 0XFCC1, 0XFD81, 0X3D40, 0XFF01, 0X3FC0, 0X3E80, 0XFE41,
0XFA01, 0X3AC0, 0X3B80, 0XFB41, 0X3900, 0XF9C1, 0XF881, 0X3840,
0X2800, 0XE8C1, 0XE981, 0X2940, 0XEB01, 0X2BC0, 0X2A80, 0XEA41,
0XEE01, 0X2EC0, 0X2F80, 0XEF41, 0X2D00, 0XEDC1, 0XEC81, 0X2C40,
0XE401, 0X24C0, 0X2580, 0XE541, 0X2700, 0XE7C1, 0XE681, 0X2640,
0X2200, 0XE2C1, 0XE381, 0X2340, 0XE101, 0X21C0, 0X2080, 0XE041,
0XA001, 0X60C0, 0X6180, 0XA141, 0X6300, 0XA3C1, 0XA281, 0X6240,
0X6600, 0XA6C1, 0XA781, 0X6740, 0XA501, 0X65C0, 0X6480, 0XA441,
0X6C00, 0XACC1, 0XAD81, 0X6D40, 0XAF01, 0X6FC0, 0X6E80, 0XAE41,
0XAA01, 0X6AC0, 0X6B80, 0XAB41, 0X6900, 0XA9C1, 0XA881, 0X6840,
0X7800, 0XB8C1, 0XB981, 0X7940, 0XBB01, 0X7BC0, 0X7A80, 0XBA41,
0XBE01, 0X7EC0, 0X7F80, 0XBF41, 0X7D00, 0XBDC1, 0XBC81, 0X7C40,
0XB401, 0X74C0, 0X7580, 0XB541, 0X7700, 0XB7C1, 0XB681, 0X7640,
0X7200, 0XB2C1, 0XB381, 0X7340, 0XB101, 0X71C0, 0X7080, 0XB041,
0X5000, 0X90C1, 0X9181, 0X5140, 0X9301, 0X53C0, 0X5280, 0X9241,
0X9601, 0X56C0, 0X5780, 0X9741, 0X5500, 0X95C1, 0X9481, 0X5440,
0X9C01, 0X5CC0, 0X5D80, 0X9D41, 0X5F00, 0X9FC1, 0X9E81, 0X5E40,
0X5A00, 0X9AC1, 0X9B81, 0X5B40, 0X9901, 0X59C0, 0X5880, 0X9841,
0X8801, 0X48C0, 0X4980, 0X8941, 0X4B00, 0X8BC1, 0X8A81, 0X4A40,
0X4E00, 0X8EC1, 0X8F81, 0X4F40, 0X8D01, 0X4DC0, 0X4C80, 0X8C41,
0X4400, 0X84C1, 0X8581, 0X4540, 0X8701, 0X47C0, 0X4680, 0X8641,
0X8201, 0X42C0, 0X4380, 0X8341, 0X4100, 0X81C1, 0X8081, 0X4040 };

unsigned char nTemp;
unsigned short int wCRCWord = 0xFFFF;

   while (wLength--)
   {
      nTemp = *nData++ ^ wCRCWord;
      wCRCWord >>= 8;
      wCRCWord ^= wCRCTable[nTemp];
   }
   return wCRCWord;

}

void read_dht22_humidity_and_temperature(int *hum, int *temp)
{
	unsigned int humidity=0, i=0,temperature=0;
	unsigned int mask=0x80000000;
	RCC->AHBENR|=1; //GPIOA ABH bus clock ON. p154
	GPIOA->MODER|=0x1000; //GPIOA pin 6 to output. p184
	GPIOA->ODR|=0x40; //0100 0000 set bit 6. p186
	delay_Ms(10);
	GPIOA->ODR&=~0x40; //low-state at least 500 us
	delay_Ms(1);
	GPIOA->ODR|=0x40; //pin 6 high state and sensor gives this 20us-40us
	GPIOA->MODER&=~0x3000; //GPIOA pin 6 to input. p184

	//response from sensor
	while((GPIOA->IDR & 0x40)){}
	while(!(GPIOA->IDR & 0x40)){}
	while((GPIOA->IDR & 0x40)){}

	//read values from sensor
	while(i<32)
	{
		while(!(GPIOA->IDR & 0x40)){}

		delay_Us(35);

		if((GPIOA->IDR & 0x40)&&i<16)
		{
			humidity=humidity|(mask>>16);
		}
		if((GPIOA->IDR & 0x40)&&i>=16)
		{
			temperature=temperature|mask;
		}
		mask=(mask>>1);
		i++;

		while((GPIOA->IDR & 0x40)){}
	}
	*hum=(int)humidity;
	*temp=(int)temperature;
}

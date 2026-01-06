/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
	* @IO             : CHANNEL1 PA7
											CHANNEL2 PA4
											CHANNEL3 PA3
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "adc.h"
#include "dma.h"
#include "fatfs.h"
#include "rtc.h"
#include "sdio.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"
#include "stdio.h"
#include <string.h>
#include "fsmc.h"


/***********配置参数****************************************************/
#define THRESHOLD_A     413        // 阈值a				16V对应0.333V对应413
#define THRESHOLD_B     931        // 阈值b				36V对应0.75V对应931
#define THRESHOLD_C     3878        // 阈值c				150V对应3.125对应3878
#define MAX_INTERVALS   50          // 最大有效区间数（冗余设计）

// 1. 结果缓存双缓冲（解决SD卡阻塞）
#define RESULT_BUF_SIZE 500  // 单个结果缓冲区大小（可存300个区间，应对100ms数据量）

#define ADC_SAMPLE_PERIOD_US 1
/***********ADC双缓冲配置***********************************************/
//  调整缓冲区大小  100,000 点 = 100ms (1us/点) 6个缓冲区共占用 600,000 * 2 Bytes = 1.2MB，完全存得下(EMI508是2MB)
#define ADC_BUF_SIZE 50000          //DMA最大是65535
//  定义外部SRAM的基地址
#define EXT_SRAM_BASE_ADDR  0x68000000
//  将缓冲区映射到外部SRAM，我们不再定义数组，而是定义指针指向固定的外部地址 
// uint16_t 占2字节，所以地址偏移量是 ADC_BUF_SIZE * 2 (但在指针运算中，+1就是+2字节，所以直接加索引即可)
volatile uint16_t *ADC_BUFA = (volatile uint16_t *)(EXT_SRAM_BASE_ADDR);
volatile uint16_t *ADC_BUFB = (volatile uint16_t *)(EXT_SRAM_BASE_ADDR) + (ADC_BUF_SIZE * 1);
volatile uint16_t *ADC_BUFC = (volatile uint16_t *)(EXT_SRAM_BASE_ADDR) + (ADC_BUF_SIZE * 2);
volatile uint16_t *ADC_BUFD = (volatile uint16_t *)(EXT_SRAM_BASE_ADDR) + (ADC_BUF_SIZE * 3);
volatile uint16_t *ADC_BUFE = (volatile uint16_t *)(EXT_SRAM_BASE_ADDR) + (ADC_BUF_SIZE * 4);
volatile uint16_t *ADC_BUFF = (volatile uint16_t *)(EXT_SRAM_BASE_ADDR) + (ADC_BUF_SIZE * 5);

volatile uint8_t BUFA_flag=0;								//缓冲区A就绪标志
volatile uint8_t BUFB_flag=0;								//缓冲区B就绪标志
volatile uint8_t BUFC_flag=0;								//缓冲区C就绪标志
volatile uint8_t BUFD_flag=0;								//缓冲区D就绪标志
volatile uint8_t BUFE_flag=0;								//缓冲区E就绪标志
volatile uint8_t BUFF_flag=0;								//缓冲区F就绪标志
uint32_t BufA_start_us = 0, BufB_start_us = 0;  // 缓冲区起始时间（us）这里用uint64_t，是因为用us计数，如果用32位，71.6分就会数据溢出
uint32_t BufC_start_us = 0, BufD_start_us = 0;
uint32_t BufE_start_us = 0, BufF_start_us = 0;
volatile uint8_t DMA_CurrentBuf=0;  //当前DMA写入的缓冲区（0=BUFA，1=BUFB）
volatile uint8_t DMA2_CurrentBuf=0;
volatile uint8_t DMA3_CurrentBuf=0;
uint16_t *current_buf = NULL;
uint8_t buf_ready_flag = 0;
extern DMA_HandleTypeDef hdma_adc1;
extern DMA_HandleTypeDef hdma_adc2;
extern DMA_HandleTypeDef hdma_adc3;

/***********时间基准***************************************************/
volatile uint32_t sys_time_us = 0;
// 定义全局变量，记录每个通道上一次处理结束的时间点
uint32_t last_buf_end_us[3] = {0, 0, 0};
/***********sd卡部分参数***********************************************/
FIL fil_a;
UINT bw_a;
FATFS *fs_ptr;  // 定义文件系统指针（用于f_getfree输出）
uint32_t total;  // 总容量
uint32_t free1;   // 剩余容量
extern FATFS fs[_VOLUMES];  // 添加fs的定义
FRESULT fr;       // 操作结果

uint8_t sd_file_opened = 0;  // 标记文件是否已打开

/* 全局控制标志 */
volatile uint8_t g_check_flush_request = 0; // 由TIM4触发，通知主循环检查超时
/************有效区间结果结构体*****************************************/
typedef struct 
{
    uint64_t start_time;  // 区间起始时间（us）
		uint8_t channel;      // 通道号
    uint8_t range;        // 范围：1(a<x<b)、2(b<x<c)、3(x>c)
    uint32_t duration;    // 持续时间（us）
//    uint16_t max_val;     // 区间最大值
} IntervalResult;
IntervalResult results[MAX_INTERVALS];  // 结果数组
uint8_t result_cnt = 0;                 // 结果计数

typedef struct {
    uint8_t in_valid;           // 当前是否在有效区间
    uint32_t start_time_us;     // 未完成区间的起始时间
    uint16_t current_max;       // 未完成区间的最大值
} ADC_Status;
ADC_Status adc_status[3] = {0};  // 3路ADC的状态（索引0=ADC1，1=ADC2，2=ADC3）

#define MAX_DURATION_US 1000000  // 最大持续时间阈值（1秒 = 1e6微秒）

/************结果缓冲结构体*********************************************/
typedef struct 
{
  IntervalResult data[RESULT_BUF_SIZE];  // 区间数据数组
  volatile uint16_t cnt;                          // 当前缓存的区间数
  volatile uint8_t ready;                         // 1=缓冲区满，可写入SD卡
	volatile uint32_t start_us;     // 缓冲区开始缓存的时间戳（sys_time_us）
} ResultBuffer;

// 双缓冲实例：A和B
ResultBuffer res_bufA = {0};
ResultBuffer res_bufB = {0};
ResultBuffer res_bufC = {0};
ResultBuffer res_bufD = {0};
ResultBuffer res_bufE = {0};
ResultBuffer res_bufF = {0};
ResultBuffer *current_res_buf[3] = {&res_bufA,&res_bufC,&res_bufE};  // 当前处理逻辑写入的缓冲区


static uint32_t sd_write_count = 0;
/***************配置TIME***********************************************/
// 定义备份寄存器魔术字 (用于标记 RTC 是否已初始化)
#define RTC_BKP_MAGIC_NUMBER  0x5050    //跟rtc初始化里面保持一致
FIL t_file;
/*********************************************************************/
int fputc(int ch,FILE *f)
{
	HAL_UART_Transmit(&huart1, (uint8_t *)&ch, 1, 10);//huart1需要根据你的配置修改
	return (ch);
}
// 从 current_time 中获取时间并格式化为字符串（"YYYY-MM-DD HH:MM:SS"）
void get_rtc_time(char* time_buf) {
    // 1. 调用 RTC_Get() 更新 current_time 为最新时间
    RTC_Get();  // 执行后，current_time 已包含当前时间

    // 2. 从 current_time 结构体中提取各时间分量
    uint16_t year  = current_time.w_year;   // 年份（如2025）
    uint8_t  month = current_time.w_month;  // 月份（1-12）
    uint8_t  day   = current_time.w_date;   // 日期（1-31）
    uint8_t  hour  = current_time.hour;     // 小时（0-23）
    uint8_t  min   = current_time.min;      // 分钟（0-59）
    uint8_t  sec   = current_time.sec;      // 秒（0-59）

    // 3. 格式化为字符串（确保两位数对齐，补0）
    // 格式示例："2025-10-18 15:30:45"（共19个字符 + 结束符\0，总20字节）
    sprintf(time_buf, "%04d-%02d-%02d %02d:%02d:%02d",
            year,    // 年（4位，不足补0，如2025）
            month,   // 月（2位，不足补0，如05→5月）
            day,     // 日（2位，不足补0，如03→3日）
            hour,    // 时（2位，不足补0，如09→9点）
            min,     // 分（2位，不足补0，如08→8分）
            sec);    // 秒（2位，不足补0，如02→2秒）
}

// 模拟函数：采集ADC值（需替换为实际ADC读取函数）
float adc_read(void) {
    // 实际应用中需从ADC硬件读取，此处为示例（随机生成10.0~16.0的值）
    return 10.0 + (float)(rand() % 60) / 10.0;  // 10.0~15.9
}
/**
  * @brief  检查 SD 卡是否有 TIME.TXT，如果有则校时；
  * 如果没有，则检查备份域是否掉电，决定是否使用默认时间。
  * @note   该函数应该在 SD 卡挂载(f_mount)成功后调用
  */
void Check_RTC_Time_Config(void)
{
    
    char time_buffer[40];
    UINT br;
    FRESULT res;
    
    printf("--- 开始 RTC 时间检查流程 ---\r\n");

    /* ============================================================ */
    /* 步骤 1: 优先检查 SD 卡有没有 TIME.TXT (最高优先级)           */
    /* ============================================================ */
    res = f_open(&t_file, "0:/TIME.TXT", FA_READ); // 尝试去掉 "0:/"，或者保留
//    printf("尝试打开文件，结果代码: %d\r\n", res); // <--- 加上这句打印！
    
   
    if (res == FR_OK) 
    {
        printf("[RTC] 发现 TIME.TXT，准备更新时间...\r\n");
        
        // 读取文件内容 (读取前30个字节足够了)
        memset(time_buffer, 0, sizeof(time_buffer));
        f_read(&t_file, time_buffer, 25, &br);
        f_close(&t_file); // 读取完立刻关闭
        
        // 解析时间字符串 "2025-01-05 15:30:00"
        int year, month, day, hour, min, sec;
        
        // sscanf 解析成功返回读取到的参数个数，应该是 6 个
        if (sscanf(time_buffer, "%d-%d-%d %d:%d:%d", 
                   &year, &month, &day, &hour, &min, &sec) == 6)
        {
            RTC_DateTypeDef sDate = {0};
            RTC_TimeTypeDef sTime = {0};
            
            // F4 HAL库通常使用 BCD 格式的 2 位年份 (0-99)
            // 如果你输入 2025，这里需要减去 2000
            if(year >= 2000) year -= 2000; 
            
            sDate.WeekDay = RTC_WEEKDAY_MONDAY; // 星期几如果不重要，固定写一个即可
            sDate.Month = (uint8_t)month;
            sDate.Date = (uint8_t)day;
            sDate.Year = (uint8_t)year;
            
            if (HAL_RTC_SetDate(&hrtc, &sDate, RTC_FORMAT_BIN) == HAL_OK)
            {
                sTime.Hours = (uint8_t)hour;
                sTime.Minutes = (uint8_t)min;
                sTime.Seconds = (uint8_t)sec;
                sTime.DayLightSaving = RTC_DAYLIGHTSAVING_NONE;
                sTime.StoreOperation = RTC_STOREOPERATION_RESET;
                
                if (HAL_RTC_SetTime(&hrtc, &sTime, RTC_FORMAT_BIN) == HAL_OK)
                {
                    printf("[RTC] 时间更新成功！当前设为: 20%02d-%02d-%02d %02d:%02d:%02d\r\n", 
                           year, month, day, hour, min, sec);
                    
                    // 【关键步骤】写入备份寄存器标记：证明我有电且时间准了
                    HAL_RTCEx_BKUPWrite(&hrtc, RTC_BKP_DR1, RTC_BKP_MAGIC_NUMBER);
                    
                    // 【关键步骤】删除文件 (或改名为 TIME.BAK)
                    // 建议改名，方便用户插卡确认刚才是不是改成功了
                    f_unlink("0:/TIME.TXT");       // 直接删除
                    // f_rename("0:/TIME.TXT", "0:/TIME.BAK"); // 或者改名备份
                    printf("[RTC] TIME.TXT 已删除，防止下次重复设置。\r\n");
                    return; // 任务完成，直接返回
                }
            }
        }
        else
        {
            printf("[RTC] 错误：TIME.TXT 格式不对！请检查是否为 YYYY-MM-DD HH:MM:SS\r\n");
        }
    }
    else
    {
        printf("[RTC] 未发现 TIME.TXT 文件。\r\n");
    }

    /* ============================================================ */
    /* 步骤 2: 既然没文件，检查 RTC 是否已经在运行 (备份域检查)     */
    /* ============================================================ */
    
    // 读取备份寄存器 DR1
    uint32_t bkp_flag = HAL_RTCEx_BKUPRead(&hrtc, RTC_BKP_DR1);
    
    if (bkp_flag == RTC_BKP_MAGIC_NUMBER)
    {
        printf("[RTC] 备份域标记正常 (0x5050)。电池有电，RTC 正在后台运行，保持原样。\r\n");
        // 这里什么都不用做，直接用当前 RTC 时间即可
    }
    else
    {
       // 如果跑到这里，说明 MX_RTC_Init 也没拦住（极少见），或者两个函数的标记定义不一致
        printf("[RTC] 警告：标记不匹配 (读取值: 0x%04X)！\r\n", bkp_flag);
    }
}
void SD_Init(void)
{
	uint8_t res = 0;
	
	while(MX_SDIO_SD_Init())
	{							//初始化
		printf("SD Card Error!\r\n");
	}
	printf("检测到SD卡!\r\n");
	//相较原子，缺少生成内存空间
	res=f_mount(&fs[0], "0:", 1);        /* 挂载SD卡 */
	if(res != FR_OK)
	{
		 printf("SD卡挂载失败！错误码：%d\r\n", res);
     while (1);
	}
	res=f_stat("0:/",NULL);								//get 文件状态
	if(res==FR_NO_FILE){									//如果无文件
					f_setlabel((const TCHAR *)"0:Betech");			//“磁盘号：卷标”，卷标最大长度11个字符
					res = f_mkfs("0:", 0, 0, 0, _MAX_SS);			  //格式化SD卡，簇大小自动分配，0，0默认即可，缓冲区大小_MAX_SS
					if(res==FR_OK){	
													printf("SD Format Finish\r\n");
							}
							else{
										printf("SD Format Error 错误码：%d\r\n",res);
									}
			}
			else{
						// 已有文件系统，跳过格式化
						printf("SD卡已存在文件系统，无需格式化\r\n");
					}
			
		/* ------------------------------------------------ */
    /* 在 SD 卡准备好之后，文件还没打开之前，插入这一句 */
    /* ------------------------------------------------ */
    Check_RTC_Time_Config();			
					
		
		res=f_open(&fil_a , "0:/ADC_DATA.csv",FA_OPEN_ALWAYS );			//打开文件，写操作
		if(res==FR_OK){
//					f_write (&fil_a, "电压值为10.8V\r\n", 13, &bw_a);								//写具体数据
					f_close(&fil_a);
					printf("文件写入成功！\r\n");
		  }
		  else{
					printf("文件打开失败！错误码：%d\r\n", res);											
				}
		
		 // 获取SD卡容量
    res = f_getfree("0:", &free1, &fs_ptr);										//getSD空余空间
    if (res == FR_OK) {
        total = (fs_ptr->n_fatent - 2) * fs_ptr->csize / 2;   // 总容量(KB)  FATFS表项数*扇区数，扇区数为512，换算成kb就是/2，-2是因为固定2个不可用
        free1 = free1 * fs_ptr->csize / 2;                    // 剩余容量(KB) 剩余表项数*扇区数
        printf("SD卡总容量：%u MB\r\n", total >> 10);					//  >>10即/1024，换算成MB。
        printf("SD卡剩余容量：%u MB\r\n", free1 >> 10);
    } 
		else {
        printf("获取容量失败！错误码：%d\r\n", res);
    }
}



void SystemClock_Config(void);
void ProcessBuffer(uint16_t *buf, uint32_t buf_start_us,uint8_t channel);
void RecordInterval(uint32_t start_idx, uint32_t end_idx, uint16_t max_val,uint8_t channel);
void WriteToSD(ResultBuffer *buf);
void CheckAndFlushBuffers(void);
/* 获取微秒级系统时间 (使用TIM5直接读取) */
static inline uint32_t Get_SysTime_US(void) 
{
    return __HAL_TIM_GET_COUNTER(&htim5);
}
int main(void)
{
  HAL_Init();

  SystemClock_Config();

  MX_GPIO_Init();
  MX_DMA_Init();
	MX_FSMC_Init();
	
  MX_ADC1_Init();
  MX_RTC_Init();
  MX_ADC2_Init();
  MX_ADC3_Init();

  MX_TIM2_Init();
  MX_TIM4_Init();
  MX_TIM5_Init();
  MX_FATFS_Init();
  MX_USART1_UART_Init();
	
	SD_Init();

	// 初始化时间基准
  HAL_TIM_Base_Start(&htim5); // 启动微秒计数器 (不要开中断)
	
	DMA_CurrentBuf = 0;  // 初始用BUFA
	DMA2_CurrentBuf = 0;  // 初始用BUFC
	DMA3_CurrentBuf = 0;  // 初始用BUFE

	HAL_ADC_Start_DMA(&hadc1,(uint32_t*)ADC_BUFA,ADC_BUF_SIZE);  //不要问我为什么，这个要加在开启定时前，
	HAL_ADC_Start_DMA(&hadc2,(uint32_t*)ADC_BUFC,ADC_BUF_SIZE); 
	HAL_ADC_Start_DMA(&hadc3,(uint32_t*)ADC_BUFE,ADC_BUF_SIZE); 

	HAL_TIM_Base_Start(&htim2);

	// 5. 启动TIM4（最后启动，非实时任务不影响初始化）
  HAL_TIM_Base_Start_IT(&htim4);  // 启动TIM4，开始100ms异步写入SD卡

  while (1)
  {
 //		printf("文件指针：%lu\n", fil_a.fptr);
		if(BUFA_flag){
//										HAL_GPIO_TogglePin(GPIOC,GPIO_PIN_0);
										ProcessBuffer(ADC_BUFA, BufA_start_us,0);     //900us
										BUFA_flag=0;
									}
		if(BUFB_flag){
										ProcessBuffer(ADC_BUFB, BufB_start_us,0);
										BUFB_flag=0;
			//HAL_GPIO_TogglePin(GPIOC,GPIO_PIN_0);
									}
		if(BUFC_flag){
										ProcessBuffer(ADC_BUFC, BufC_start_us,1);     //
										BUFC_flag=0;	
//			HAL_GPIO_TogglePin(GPIOC,GPIO_PIN_0);

									}
		if(BUFD_flag){
										ProcessBuffer(ADC_BUFD, BufD_start_us,1);
										BUFD_flag=0;
			//HAL_GPIO_TogglePin(GPIOC,GPIO_PIN_0);

									}
		if(BUFE_flag){
										ProcessBuffer(ADC_BUFE, BufE_start_us,2);     //
										BUFE_flag=0;
//			HAL_GPIO_TogglePin(GPIOC,GPIO_PIN_0);
			
									}
		if(BUFF_flag){
										ProcessBuffer(ADC_BUFF, BufF_start_us,2);
										BUFF_flag=0;
			//HAL_GPIO_TogglePin(GPIOC,GPIO_PIN_0);
									}
		
		/* -------- 任务2: SD卡写入管理 (统一入口) -------- */
    
    // 触发条件1: 定时器心跳 (处理超时数据)
    if (g_check_flush_request) {
        g_check_flush_request = 0;
        CheckAndFlushBuffers();
    }
    
    // 触发条件2: 任何一个缓冲区满了 (Ready)
    // 轮询所有ResultBuffer的状态
    if (res_bufA.ready) WriteToSD(&res_bufA);
    if (res_bufB.ready) WriteToSD(&res_bufB);
    if (res_bufC.ready) WriteToSD(&res_bufC);
    if (res_bufD.ready) WriteToSD(&res_bufD);
    if (res_bufE.ready) WriteToSD(&res_bufE);
    if (res_bufF.ready) WriteToSD(&res_bufF);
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

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE|RCC_OSCILLATORTYPE_LSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.LSEState = RCC_LSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 168;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 7;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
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
// 检查并写入超时的数据
void CheckAndFlushBuffers(void) 
{
    uint32_t now = Get_SysTime_US();
    ResultBuffer *buffers[] = {&res_bufA, &res_bufB, &res_bufC, &res_bufD, &res_bufE, &res_bufF};
    
    for (int i = 0; i < 6; i++) {
        ResultBuffer *buf = buffers[i];
        // 如果缓冲区有数据，且 (当前时间 - 第一条数据时间) > 超时阈值
        if (buf->cnt > 0 && !buf->ready) {
            if ((now - buf->start_us) >= 2000000) {
                // 强制标记为Ready，让主循环下一次迭代去写
                // 或者直接写也可以
                HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_0); // Debug LED
                WriteToSD(buf); 
            }
        }
    }
}
//缓冲区处理函数
void ProcessBuffer(uint16_t *buf, uint32_t buf_start_us,uint8_t channel)
{
		uint32_t expected_start = last_buf_end_us[channel];
    uint32_t diff = 0;
    
    if (buf_start_us >= expected_start) {
        diff = buf_start_us - expected_start;
    } else {
        // 32位溢出回滚情况，很少见但要处理
        diff = (0xFFFFFFFF - expected_start) + buf_start_us + 1;
    }

    // 判读：如果断层超过 100us（或者一个采样周期），说明中间丢缓冲区了
    // 注意：系统刚启动时 last_buf_end_us 是 0，也会触发一次，这是正常的
    if (diff > 100 && last_buf_end_us[channel] != 0) 
    {
        // 发生了严重的数据丢失（SD卡卡顿导致 DMA 覆盖了数据）
        // 必须立刻重置状态机，否则会产生 42ms 的假脉冲
        adc_status[channel].in_valid = 0; 
        adc_status[channel].start_time_us = 0;
        adc_status[channel].current_max = 0;
        
        // 可选：亮个灯提示丢数据了
        // HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_1); 
    }
	
	
	uint8_t in_valid = adc_status[channel].in_valid;  // 继承上一个缓冲区的状态，是否在有效区间
  uint32_t start_time_us = 0;            // 区间起始绝对时间（而非索引）
  uint16_t current_max =0;			//区间最大值
	
	
	// 若上一个缓冲区有未完成的有效区间，继承其起始时间和最大值
  if (in_valid) 
	{
    start_time_us = adc_status[channel].start_time_us;
    current_max = adc_status[channel].current_max;
  } 

	
	//遍历1024个数据
  for (uint32_t i = 0; i < ADC_BUF_SIZE; i++) 
	{
    uint16_t x = buf[i];
		uint32_t current_time_us = buf_start_us + i;  // 当前数据的绝对时间（us）				
    if (x > THRESHOLD_A)		//是否在有效区间
		{

      if (!in_valid)				//如果不在
				{
					in_valid = 1;			//开始有效区间置1
					start_time_us = current_time_us;  // 记录起始绝对时间;		
					current_max = x;	//最大值赋值
				} 
			else {								//如果在
							if (x > current_max) current_max = x;			//判断当前值是否大于记录值，如果大，最大值替换为当前值
				
							 // 核心修改：检查是否超过1秒阈值，超过则强制分割
							if (current_time_us - start_time_us >= MAX_DURATION_US)
							{
								// 记录到当前时间点的区间
								RecordInterval(start_time_us, current_time_us, current_max,channel);
								// 开启新的区间（从下一个数据开始）
								start_time_us = current_time_us + 1;
								current_max = x;  // 新区间初始最大值为当前值
								}
						}
    } 
		else 										//如果不在有效区间
				{
					
						if (in_valid) 		//判断之前是否在有效区间
						{ 

										in_valid = 0;			//如果之前在，赋值让它不在
										RecordInterval(start_time_us, current_time_us-1, current_max,channel);		//记录结果

						}

				}
  }

  // 处理当前缓冲区末尾的未完成区间（保存到全局变量，供下一个缓冲区衔接）
  adc_status[channel].in_valid = in_valid;
  if (in_valid)
	{
    adc_status[channel].start_time_us = start_time_us;
    adc_status[channel].current_max = current_max;
  }
	last_buf_end_us[channel] = buf_start_us + (ADC_BUF_SIZE * ADC_SAMPLE_PERIOD_US);

}
// 记录区间信息
void RecordInterval(uint32_t start_us, uint32_t end_us, uint16_t max_val,uint8_t channel) //修改：start_us，end_us原uint16_t改成uint32_t
{
	ResultBuffer *buf = current_res_buf[channel];
	// 如果该缓冲区刚开始存第一条数据，记录时间戳用于超时检测
    if (buf->cnt == 0) {
        buf->start_us= Get_SysTime_US();
    }
	// 缓冲满则切换
    if (buf->cnt >= RESULT_BUF_SIZE)
    {
        buf->ready = 1;
				if(channel==0){current_res_buf[0]=(current_res_buf[0]==&res_bufA)? &res_bufB : &res_bufA;}
				else if(channel==1){current_res_buf[1]=(current_res_buf[1]== &res_bufC)? &res_bufD : &res_bufC;}
				else if(channel==2){current_res_buf[2]=(current_res_buf[2]==&res_bufE)? &res_bufF : &res_bufE;}
        return;
    }

	// 新增超时触发逻辑：即使cnt未达标，缓存超过2秒也强制置位ready
//  uint32_t current_us = sys_time_us;
//  if (current_us - buf->start_us >= 2000000) {  // 2秒=2,000,000us
//    buf->ready = 1;  // 超时强制标记为就绪
//    if(channel==0){current_res_buf[0]=(current_res_buf[0]== &res_bufA)? &res_bufB : &res_bufA;}
//		else if(channel==1){current_res_buf[1]=(current_res_buf[1]== &res_bufC)? &res_bufD : &res_bufC;}
//		else if(channel==2){current_res_buf[2]=(current_res_buf[2]== &res_bufE)? &res_bufF : &res_bufE;}
//    return;
//  }


//  IntervalResult *res = &results[result_cnt];
	IntervalResult *res = &buf->data[buf->cnt];
	
	if (end_us < start_us)
    {

        // 可以选择不记录这个错误的区间，或者采取其他措施
        return; 
    }
  res->duration = end_us - start_us + 1;  // 持续时间（us）//+1
		
		uint8_t temp_range;
		if (max_val < THRESHOLD_B) temp_range = 1;
    else if (max_val < THRESHOLD_C) temp_range = 2;
    else temp_range = 3;

    // 2. 【核心修改】过滤逻辑
    // 如果是 通道1 (channel==0) 并且 档位是1 (temp_range==1)
    // 则直接退出函数，不进行 buf->cnt++，相当于丢弃这条数据
    if (channel == 2 && temp_range == 1) {
        return; 
    }
		// 3. 如果通过了上面的过滤，才正式赋值并保存
    res->range = temp_range;        // 赋值刚才算好的档位
    res->duration = end_us - start_us + 1; 
//    res->max_val = max_val;
    res->channel = channel + 1;     // 这里的channel+1说明channel 0就是通道1
    buf->cnt++;  // 只有没被return掉，才会执行这一步，有效计数+1
		
//  if (max_val < THRESHOLD_B) res->range = 1;
//  else if (max_val < THRESHOLD_C) res->range = 2;
//  else res->range = 3;
//  res->max_val = max_val;
//	res->channel = channel + 1;
//	buf->cnt++;  // 计数+1

}
void WriteToSD(ResultBuffer *buf) 
{
  if (buf->cnt == 0) {
        buf->ready = 0; // 复位标志
        return;
    }
	
	FILINFO fno;  // 文件信息结构体（用于判断文件是否存在）
  char rtc_time[20];             // 存放RTC时间字符串
  char line[64];
	
	UINT bw;  // 局部变量，避免全局变量干扰
	
  RTC_Get();
	
	uint16_t write_len;

	if (!sd_file_opened) 
		{
			fr = f_open(&fil_a, "0:/ADC_DATA.csv", FA_WRITE | FA_OPEN_APPEND);// | FA_CREATE_NEW
			if (fr != FR_OK) {
        printf("文件打开失败！错误码：%d\r\n", fr);
        return;
    }
			if (fr == FR_EXIST) {  // 若文件已存在，直接打开追加
														fr = f_open(&fil_a, "0:/ADC_DATA.csv", FA_WRITE | FA_OPEN_APPEND);
													}

							// 首次打开文件时，写入标题行（方便表格识别列）
//				const char *title = "时间,通道,档位,持续时间(us),最大值(V)\r\n";
				const char *title = "时间,通道,档位,持续时间(us)\r\n";									
				fr = f_write(&fil_a, title, strlen(title), &bw);
													
				sd_file_opened = 1;
		}
	
  for (uint8_t i = 0; i < buf->cnt; i++) 
	{
		// 有效：格式化一行数据（带时间戳和换行）
    get_rtc_time(rtc_time);  // 获取当前时间
    IntervalResult *res = &buf->data[i];
	 // 格式化数据（确保字符串有效）
//		 write_len = sprintf(line, "%s,%hhu,%hhu,%lu,%.2f\r\n",
//                        rtc_time,res->channel, res->range, res->duration, (res->max_val*0.0386));     //3.3/4095*衰减倍数=3.3/4095*48=0.0386
    write_len = sprintf(line, "%s,%hhu,%hhu,%lu\r\n",
                        rtc_time,res->channel, res->range, res->duration);     //3.3/4095*衰减倍数=3.3/4095*48=0.0386
		fr = f_write(&fil_a, line, strlen(line), &bw);//bw_a
			if (fr != FR_OK) {
//			f_open(&fil_a, "0:/ADC_DATA.csv", FA_WRITE | FA_OPEN_APPEND);
            printf("写入失败！错误码：%d，行：%s\r\n", fr, line);
            break;
        }
  }
// 不要每次都 Sync！积攒够了再 Sync！
    static uint16_t sync_counter = 0;
    sync_counter++;

    // 每写入 10 次（即200个脉冲），或者缓冲区数据特别少（可能是最后一点数据）时才 Sync
    if (sync_counter >= 10 || buf->cnt < RESULT_BUF_SIZE) {
        fr = f_sync(&fil_a);
        sync_counter = 0;
        if (fr != FR_OK) {
             printf("Sync Error: %d\r\n", fr);
             sd_file_opened = 0; 
        }
    }
    // 注意：如果不 Sync，数据在断电瞬间可能会丢失最后几百毫秒的内容
    // 但换来的是写入速度提升 5~10 倍，极大减少丢包概率
//	f_sync(&fil_a);
	// 清空缓冲区状态
    buf->cnt = 0;
    buf->ready = 0;
//	__enable_irq;
//  f_close(&fil_a);

  
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc) 
{		
		uint32_t now = Get_SysTime_US();
    // 估算缓冲区起始时间 = 当前时间 - (点数 * 周期)
    // 注意：这假设DMA传输刚刚结束，误差在几微秒内，对于这种应用足够
    uint32_t estimated_start = now - (ADC_BUF_SIZE * ADC_SAMPLE_PERIOD_US);
if (hadc == &hadc1) {

    // 1. 先停止当前DMA（确保安全切换地址）
    HAL_DMA_Abort(&hdma_adc1);

    // 2. 根据当前缓冲区，切换到另一个缓冲区+更新标志
    if (DMA_CurrentBuf == 0) {  // 上一轮用的是BUFA，这次切换到BUFB
      BUFA_flag = 1;            // 通知主循环处理BUFA
      BufA_start_us = estimated_start;  // 补BUFA的起始时间（传输用了ADC_BUF_SIZE个us）
      
      // 配置DMA下一轮传输：内存地址=BUFB，长度=ADC_BUF_SIZE
      hdma_adc1.Instance->M0AR = (uint32_t)ADC_BUFB;
      DMA_CurrentBuf = 1;       // 标记当前缓冲区为BUFB
    } else {  // 上一轮用的是BUFB，这次切换到BUFA
      BUFB_flag = 1;            // 通知主循环处理BUFB
      BufB_start_us = estimated_start;  // 补BUFB的起始时间
      
      // 配置DMA下一轮传输：内存地址=BUFA，长度=ADC_BUF_SIZE
      hdma_adc1.Instance->M0AR = (uint32_t)ADC_BUFA;
      DMA_CurrentBuf = 0;       // 标记当前缓冲区为BUFA
    }

    // 3. 重启DMA（关键：普通模式需手动重启，外设地址固定为ADC1->DR）
    HAL_ADC_Start_DMA(&hadc1, (uint32_t*)hdma_adc1.Instance->M0AR, ADC_BUF_SIZE);

  
  }
if (hadc == &hadc2) {
    // 1. 先停止当前DMA（确保安全切换地址）
    HAL_DMA_Abort(&hdma_adc2);

    // 2. 根据当前缓冲区，切换到另一个缓冲区+更新标志
    if (DMA2_CurrentBuf == 0) {  // 上一轮用的是BUFA，这次切换到BUFB
      BUFC_flag = 1;            // 通知主循环处理BUFA
      BufC_start_us = estimated_start;  // 补BUFA的起始时间（传输用了ADC_BUF_SIZE个us）
      
      // 配置DMA下一轮传输：内存地址=BUFB，长度=ADC_BUF_SIZE
      hdma_adc2.Instance->M0AR = (uint32_t)ADC_BUFD;
      DMA2_CurrentBuf = 1;       // 标记当前缓冲区为BUFB
    } else {  // 上一轮用的是BUFB，这次切换到BUFA
      BUFD_flag = 1;            // 通知主循环处理BUFB
      BufD_start_us = estimated_start;  // 补BUFB的起始时间
      
      // 配置DMA下一轮传输：内存地址=BUFA，长度=ADC_BUF_SIZE
      hdma_adc2.Instance->M0AR = (uint32_t)ADC_BUFC;
      DMA2_CurrentBuf = 0;       // 标记当前缓冲区为BUFA
    }

    // 3. 重启DMA（关键：普通模式需手动重启，外设地址固定为ADC1->DR）
    HAL_ADC_Start_DMA(&hadc2, (uint32_t*)hdma_adc2.Instance->M0AR, ADC_BUF_SIZE);

  
  }
if (hadc == &hadc3) {
	
    // 1. 先停止当前DMA（确保安全切换地址）
    HAL_DMA_Abort(&hdma_adc3);

    // 2. 根据当前缓冲区，切换到另一个缓冲区+更新标志
    if (DMA3_CurrentBuf == 0) {  // 上一轮用的是BUFA，这次切换到BUFB
      BUFE_flag = 1;            // 通知主循环处理BUFA
      BufE_start_us = estimated_start;  // 补BUFA的起始时间（传输用了ADC_BUF_SIZE个us）
      
      // 配置DMA下一轮传输：内存地址=BUFB，长度=ADC_BUF_SIZE
      hdma_adc3.Instance->M0AR = (uint32_t)ADC_BUFF;
      DMA3_CurrentBuf = 1;       // 标记当前缓冲区为BUFB
    } else {  // 上一轮用的是BUFB，这次切换到BUFA
      BUFF_flag = 1;            // 通知主循环处理BUFB
      BufF_start_us = estimated_start;  // 补BUFB的起始时间
      
      // 配置DMA下一轮传输：内存地址=BUFA，长度=ADC_BUF_SIZE
      hdma_adc3.Instance->M0AR = (uint32_t)ADC_BUFE;
      DMA3_CurrentBuf = 0;       // 标记当前缓冲区为BUFA
    }

    // 3. 重启DMA（关键：普通模式需手动重启，外设地址固定为ADC1->DR）
    HAL_ADC_Start_DMA(&hadc3, (uint32_t*)hdma_adc3.Instance->M0AR, ADC_BUF_SIZE);

  
  }
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) 
{
 
 // TIM4 仅负责设置标志，不做重活
 if (htim->Instance == TIM4) 
	{
      g_check_flush_request = 1;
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
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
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
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */

#include "stm32f4xx.h"
#include "LED.h"
#include "Delay.h"
#include "KEY.h"
#include "USART.h"
#include "DHT11.h"
#include "OLED.h"
#include "MQ2.h"
#include "Cap.h"
#include "RC522.h"
#include "FAN_PWM.h"  // 新增：引入风扇头文件
#include "FreeRTOS.h"
#include "task.h"
#include "timers.h"

/* ===== 任务句柄 ===== */
TaskHandle_t OLED_Task_Handle   = NULL;
TaskHandle_t Key_Task_Handle    = NULL;
TaskHandle_t DHT11_Task_Handle  = NULL;
TaskHandle_t MQ2_Task_Handle    = NULL;
TaskHandle_t Ultra_Task_Handle  = NULL;
TaskHandle_t RC522_Task_Handle  = NULL;
TaskHandle_t Fan_Task_Handle    = NULL; // 新增：风扇任务句柄

/* ===== 全局业务变量 ===== */
// 当前页面编号：0-系统状态, 1-仓位检测, 2-参数设置, 3-出入库管理
uint8_t  page_index  = 0;   
uint32_t counter     = 0;   // 秒计数器
uint8_t  limit_value = 22;  // 设置页面的温度阈值参数
uint8_t  mode_status = 0;   // 出入库状态：0-入库(IN), 1-出库(OUT)
uint8_t  set_item    = 0;   // 设置页选中项：0-温度阈值, 1-低库存阈值

/* ===== 库存管理与低库存提醒变量 ===== */
uint16_t stock_count = 0;   // 当前在库货物总数
uint16_t stock_limit = 1;   // 低库存提醒阈值

/* ===== 传感器真实数值 ===== */
uint8_t  real_temp   = 0;
uint8_t  real_humi   = 0;
uint16_t smoke_value = 0;   
uint16_t smoke_limit = 1500;

/* ===== RFID 货物卡片信息及写入逻辑 ===== */
GoodsInfo_TypeDef rfid_goods = {0}; // 存储卡片数据
uint32_t target_write_id     = 100001; // 准备写入卡片的预设 ID
uint8_t  rfid_card_present   = 0;     // 1: 检测到卡片, 0: 离卡
uint8_t  rfid_op_flag        = 0;     // 1: 入库操作, 2: 出库操作
char     rfid_msg[16]        = "Ready"; 

/* ===== 风扇温控任务 ===== */
void Fan_Task(void *pvParameters)
{
    while (1)
    {
        // 判定：当实际采集的温度超过阈值 (limit_value) 时启动 PID 控温
        if (real_temp > limit_value)
        {
            // 调用 PID 控制函数，根据当前温度动态调节风扇 PWM 占空比
            fan_pid_control((float)real_temp);
        }
        else
        {
            // 温度未超过阈值，直接停转风扇
            fan_set_speed(0);
        }

        vTaskDelay(pdMS_TO_TICKS(200)); // 200ms 调整一次转速
    }
}

/* ===== 按键处理任务 ===== */
void Key_Task(void *pvParameters)
{
    uint8_t key = 0;

    while (1)
    {
        key = KEY_Scan();

        if (key == 1)
        {
            // KEY0 短按：切换页面 (0 -> 1 -> 2 -> 3 -> 0)
            page_index++;
            if (page_index >= 4) page_index = 0; 
        }
        else if (key == 4)
        {
            // KEY0 长按：在 Page 2 切换当前选中的设置项
            if (page_index == 2)
            {
                set_item = !set_item; 
            }
        }
        else if (key == 2)
        {
            // KEY1 短按：加 / 入库
            if (page_index == 2)
            {
                if (set_item == 0)
                {
                    if (limit_value < 100) limit_value++;
                }
                else
                {
                    if (stock_limit < 99) stock_limit++;
                }
            }
            else if (page_index == 3)
            {
                mode_status = 0;     
                rfid_op_flag = 1; // 触发入库写卡
            }
        }
        else if (key == 3)
        {
            // KEY1 长按：减 / 出库
            if (page_index == 2)
            {
                if (set_item == 0)
                {
                    if (limit_value > 0) limit_value--;
                }
                else
                {
                    if (stock_limit > 0) stock_limit--;
                }
            }
            else if (page_index == 3)
            {
                mode_status = 1;     
                rfid_op_flag = 2; // 触发出库写卡
            }
        }

        vTaskDelay(pdMS_TO_TICKS(50));
    }
}

/* ===== DHT11 传感器采集任务 ===== */
void DHT11_Task(void *pvParameters)
{
    DHT11_Output_Mode();
    DHT11_Set(1);
    vTaskDelay(pdMS_TO_TICKS(1000));

    while (1)
    {
        DHT11_Read_Data();

        if(check_sum == (humi_int + humi_deci + temp_int + temp_deci))
        {
            real_temp = temp_int;
            real_humi = humi_int;
        }

        vTaskDelay(pdMS_TO_TICKS(1500));
    }
}

/* ===== MQ-2 烟雾传感器采集任务 ===== */
void MQ2_Task(void *pvParameters)
{
    while (1)
    {
        smoke_value = MQ2_Get_Value();
        vTaskDelay(pdMS_TO_TICKS(300));
    }
}

/* ===== 超声波仓位检测任务 ===== */
void Ultra_Task(void *pvParameters)
{
    while (1)
    {
        myTrig();
        vTaskDelay(pdMS_TO_TICKS(200));
    }
}

/* ===== RC522 RFID 任务 (彻底解决一闪一闪问题) ===== */
void RC522_Task(void *pvParameters)
{
    uint8_t snr[4];
    uint8_t tagType[2];
    uint8_t res;

    while (1)
    {
        if (page_index == 3 || page_index == 2) 
        {
            // 1. 处理写卡命令 (按键触发)
            if (rfid_op_flag == 1) // 入库
            {
                taskENTER_CRITICAL();
                res = Warehouse_InRegister(target_write_id, 2408); 
                taskEXIT_CRITICAL();

                if (res == MI_OK)
                {
                    sprintf(rfid_msg, "IN OK!");
                    stock_count++;
                    rfid_goods.goods_id = target_write_id;
                    rfid_goods.status = 1;
                    target_write_id++;
                }
                else
                {
                    sprintf(rfid_msg, "IN Fail!");
                }
                rfid_op_flag = 0;
            }
            else if (rfid_op_flag == 2) // 出库
            {
                taskENTER_CRITICAL();
                res = Warehouse_OutRegister();
                taskEXIT_CRITICAL();

                if (res == MI_OK)
                {
                    sprintf(rfid_msg, "OUT OK!");
                    if (stock_count > 0) stock_count--;
                    rfid_goods.status = 0;
                }
                else
                {
                    sprintf(rfid_msg, "OUT Fail!");
                }
                rfid_op_flag = 0;
            }
            // 2. 稳定寻卡轮询
            else
            {
                taskENTER_CRITICAL();

                RC522_ClearBitMask(Status2Reg, 0x08); // 清除加密状态 (StopCrypto1)

                if (RC522_Request(PICC_REQALL, tagType) == MI_OK && 
                    RC522_Anticoll(snr) == MI_OK)
                {
                    RC522_Select(snr); 

                    rfid_card_present = 1;

                    if (Warehouse_ReadGoodsInfo(&rfid_goods) != MI_OK)
                    {
                        rfid_goods.goods_id = ((uint32_t)snr[0] << 24) |
                                               ((uint32_t)snr[1] << 16) |
                                               ((uint32_t)snr[2] << 8)  |
                                               ((uint32_t)snr[3]);
                    }
                }
                else
                {
                    rfid_card_present = 0;
                }

                taskEXIT_CRITICAL();
            }

            vTaskDelay(pdMS_TO_TICKS(100)); 
        }
        else
        {
            vTaskDelay(pdMS_TO_TICKS(300));
        }
    }
}  

/* ===== OLED显示任务 ===== */
void OLED_Task(void *pvParameters)
{
    char buf[64]; 
    uint8_t last_page = 0xFF; 

    /* --- 启动界面 --- */
    OLED_Clear();
    OLED_ShowString(0, 0, "System Start", 16);
    OLED_ShowString(0, 2, "FreeRTOS OK ", 16);
    OLED_ShowString(0, 4, "RFID & Cargo", 16);
    
    vTaskDelay(pdMS_TO_TICKS(1500));
    OLED_Clear();

    while (1)
    {
        counter++;

        if (page_index != last_page)
        {
            OLED_Clear();
            last_page = page_index;
        }

        // ===== 页面0: 系统状态 =====
        if (page_index == 0)
        {
            sprintf(buf, "SYS %02d:%02d:%02d", 
                    (uint8_t)(counter / 3600 % 24),
                    (uint8_t)(counter / 60 % 60),
                    (uint8_t)(counter % 60));
            OLED_ShowString(0, 0, buf, 16);

            sprintf(buf, "Temp:%dC Hum:%d%%", real_temp, real_humi);
            OLED_ShowString(0, 2, buf, 16);

            sprintf(buf, "Smoke Val: %04d", smoke_value);
            OLED_ShowString(0, 4, buf, 16);

            if (stock_count < stock_limit)
            {
                sprintf(buf, "Stock:%-2d LowWarn!", stock_count);
            }
            else
            {
                sprintf(buf, "Stock Count: %-3d", stock_count);
            }
            OLED_ShowString(0, 6, buf, 16);
        }
        // ===== 页面1: 仓位检测状态 =====
        else if (page_index == 1)
        {
            OLED_ShowString(0, 0, "--- CARGO SLOT ---", 16);

            sprintf(buf, "Dist: %.1f cm    ", s);
            OLED_ShowString(0, 2, buf, 16);

            if (s > 0.5f && s < 10.0f)
            {
                OLED_ShowString(0, 4, "State: [FULL] ", 16);
                OLED_ShowString(0, 6, "Cargo Detected", 16);
            }
            else
            {
                OLED_ShowString(0, 4, "State: [EMPTY]", 16);
                OLED_ShowString(0, 6, "No Cargo      ", 16);
            }
        }
        // ===== 页面2: 参数设置 =====
        else if (page_index == 2)
        {
            OLED_ShowString(0, 0, "--- SETTINGS ---", 16);
            
            sprintf(buf, "%sTemp Lim:%d C  ", (set_item == 0) ? ">" : " ", limit_value);
            OLED_ShowString(0, 2, buf, 16);

            sprintf(buf, "%sStock Lim:%d   ", (set_item == 1) ? ">" : " ", stock_limit);
            OLED_ShowString(0, 4, buf, 16);

            OLED_ShowString(0, 6, "K0Hold:SwitchItem", 16);
        }
        // ===== 页面3: 出入库管理 (精简顶格显示) =====
        else if (page_index == 3)
        {
            if (rfid_card_present)
            {
                sprintf(buf, "ID:%06d", rfid_goods.goods_id);
                OLED_ShowString(0, 0, buf, 16);

                sprintf(buf, "Status: %s", (rfid_goods.status == 1) ? "[IN] " : "[OUT]");
                OLED_ShowString(0, 2, buf, 16);
            }
            else
            {
                OLED_ShowString(0, 0, "ID: No Card!  ", 16);
                OLED_ShowString(0, 2, "Status: ------", 16);
            }

            sprintf(buf, "Next ID:%06d", target_write_id);
            OLED_ShowString(0, 4, buf, 16);

            sprintf(buf, "Msg: %-11s", rfid_msg);
            OLED_ShowString(0, 6, buf, 16);
        }

        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

/* ===== 硬件初始化 ===== */
static void Hardware_Init(void)
{
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_4);

    OLED_Init();
    KEY_config();
    MQ2_Init();
    CAP_config();
    RC522_Init();
    Fan_Config(); // 新增：风扇硬件初始化(定时器4与GPIO初始化)
}

/* ===== 主函数 ===== */
int main(void)
{
    Hardware_Init();

    // 创建各个硬件控制与算法任务
    xTaskCreate(Key_Task,   "Key",    256,  NULL, 3, &Key_Task_Handle);
    xTaskCreate(RC522_Task, "RC522",  512,  NULL, 3, &RC522_Task_Handle); 
    xTaskCreate(OLED_Task,  "OLED",   1024, NULL, 2, &OLED_Task_Handle);
    xTaskCreate(Fan_Task,   "Fan",    256,  NULL, 2, &Fan_Task_Handle);   // 新增：风扇PID温控任务
    xTaskCreate(MQ2_Task,   "MQ2",    256,  NULL, 1, &MQ2_Task_Handle);
    xTaskCreate(Ultra_Task, "Ultra",  256,  NULL, 1, &Ultra_Task_Handle);
    xTaskCreate(DHT11_Task, "DHT11",  512,  NULL, 1, &DHT11_Task_Handle);

    vTaskStartScheduler();

    while (1);
}
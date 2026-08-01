#include "app_menu.h"
#include "vofa.h"

TASK_MODE Task_Mode = TASK_3;
static TASK_MODE last_task_mode = (TASK_MODE)-1;
static uint8_t last_flag_move = 0xFF;
float balance_ball_target, balance_ball_current;
uint8_t flag_update = 0;

void Key_Updata_State()
{
    static uint8_t last_key_state_last;
    static uint8_t last_key_state_next;
    static uint8_t last_key_state_confirm;
    static uint8_t last_key_state_update;

    uint8_t key_state_last = !HAL_GPIO_ReadPin(GPIOC,GPIO_PIN_11);
    uint8_t key_state_next = !HAL_GPIO_ReadPin(GPIOC,GPIO_PIN_12);
    uint8_t key_state_confirm = !HAL_GPIO_ReadPin(GPIOC,GPIO_PIN_10);
    uint8_t key_state_update = !HAL_GPIO_ReadPin(GPIOE,GPIO_PIN_14);

    // 按键切换任务模式
    if (!last_key_state_next && key_state_next)
    {
        Task_Mode = (TASK_MODE)(Task_Mode + 1);
        if (Task_Mode > TASK_6) Task_Mode = TASK_2;
    }
    if (!last_key_state_last && key_state_last)
    {
        Task_Mode = (TASK_MODE)(Task_Mode - 1);
        if (Task_Mode < TASK_2) Task_Mode = TASK_6;
    }

    if (!last_key_state_confirm && key_state_confirm)
    {
        if (!flag_move)
        {
            flag_move = !flag_move;
            time_second = 0;
        }
        else
        {
            flag_move = !flag_move;
        }
    }
    if (!last_key_state_update && key_state_update)
    {
        flag_update = 1;
    }

    last_key_state_next = key_state_next;
    last_key_state_last = key_state_last;
    last_key_state_confirm = key_state_confirm;
    last_key_state_update = key_state_update;
}

/**
 * @brief 任务改变时绘制完整的标题栏、卡片外框与任务要求
 */
void Menu_Draw_Static_Frame()
{
    // 顶部状态栏底色与分割线
    LCD_Fill(0, 0, LCD_W, 28, DARKBLUE);
    LCD_DrawLine(0, 28, LCD_W, 28, CYAN);
    LCD_ShowString(8, 6, (uint8_t*)"EDC-2026 BALL-CAR", WHITE, DARKBLUE, 16, 0);
    LCD_ShowString(210, 6, (uint8_t*)"TASK:", YELLOW, DARKBLUE, 16, 0);

    // 任务卡片外框
    LCD_Fill(0, 32, LCD_W, 95, BLACK);
    LCD_DrawRectangle(4, 34, LCD_W - 4, 92, GRAYBLUE);
    LCD_DrawRectangle(5, 35, LCD_W - 5, 91, GRAYBLUE);

    // 当前任务
    switch (Task_Mode)
    {
    case TASK_2:
        LCD_ShowString(12, 42, (uint8_t*)"TASK 2: Line 1-Lap", GREEN, BLACK, 24, 0);
        LCD_ShowString(12, 70, (uint8_t*)"Req: T <= 20s | Err <= 2cm", LIGHTGREEN, BLACK, 16, 0);
        break;
    case TASK_3:
        LCD_ShowString(12, 42, (uint8_t*)"TASK 3: Ball +/-5cm", GREEN, BLACK, 24, 0);
        LCD_ShowString(12, 70, (uint8_t*)"Req: T <= 5s  | Err <= 1cm", LIGHTGREEN, BLACK, 16, 0);
        break;
    case TASK_4:
        LCD_ShowString(12, 42, (uint8_t*)"TASK 4: Line AB + Ball", GREEN, BLACK, 24, 0);
        LCD_ShowString(12, 70, (uint8_t*)"Req: T <= 8s  | Err <= 1cm", LIGHTGREEN, BLACK, 16, 0);
        break;
    case TASK_5:
        LCD_ShowString(12, 42, (uint8_t*)"TASK 5: Lap + Ball(0)", GREEN, BLACK, 24, 0);
        LCD_ShowString(12, 70, (uint8_t*)"Req: T <= 30s | Err <= 1cm", LIGHTGREEN, BLACK, 16, 0);
        break;
    case TASK_6:
        LCD_ShowString(12, 42, (uint8_t*)"TASK 6: Lap + Ball(Any)", GREEN, BLACK, 24, 0);
        LCD_ShowString(12, 70, (uint8_t*)"Req: T <= 30s | Err <= 1cm", LIGHTGREEN, BLACK, 16, 0);
        break;
    default:
        break;
    }

    // 表头
    LCD_DrawLine(0, 98, LCD_W, 98, GRAYBLUE);
    LCD_ShowString(16, 106, (uint8_t*)"TIME(s)", GRAY, BLACK, 16, 0);
    LCD_ShowString(110, 106, (uint8_t*)"POS(px)", GRAY, BLACK, 16, 0);
    LCD_ShowString(200, 106, (uint8_t*)"TGT(px)", GRAY, BLACK, 16, 0);

    // 底部系统状态分割栏
    LCD_DrawLine(0, 180, LCD_W, 180, GRAYBLUE);
    LCD_ShowString(10, 195, (uint8_t*)"STATUS:", GRAY, BLACK, 16, 0);
}

/**
 * @brief 高频动态数据更新数字及状态
 */
void Menu_Update_Dynamic_Data()
{
    // 右上角高亮任务序号
    LCD_ShowIntNum(255, 6, (uint16_t)Task_Mode + 1, 2, YELLOW, DARKBLUE, 16);

    // 2. 遥测核心参数面板 - 大号字体突显关键监控信息
    // 时间
    LCD_ShowIntNum(16, 130, time_second, 3, WHITE, BLACK, 32);

    // 小球实时视觉像素位置
    LCD_ShowIntNum(110, 130, (uint16_t)balance_ball_current, 3, CYAN, BLACK, 32);
    LCD_ShowIntNum(200, 130, (uint16_t)balance_ball_target, 3, YELLOW, BLACK, 32);

    // 运行状态大模块指示 (READY / RUNNING)
    if (flag_move != last_flag_move)
    {
        if (flag_move)
        {
            LCD_Fill(78, 188, 195, 216, RED);
            LCD_ShowString(95, 194, (uint8_t*)"RUNNING", WHITE, RED, 16, 0);
        }
        else
        {
            LCD_Fill(78, 188, 195, 216, DARKBLUE);
            LCD_ShowString(100, 194, (uint8_t*)" READY ", GREEN, DARKBLUE, 16, 0);
        }
        last_flag_move = flag_move;
    }

    // 补充实时误差监控
    if (Math_Abs(balance_ball_target - balance_ball_current) > 20.0f)
    {
        LCD_ShowString(210, 194, (uint8_t*)"ERR > ", BRRED, BLACK, 16, 0);
    }
    else
    {
        LCD_ShowString(210, 194, (uint8_t*)"STABLE ", GREEN, BLACK, 16, 0);
    }
}

void TIM_Menu_PeriodElapsedCallback()
{
    Key_Updata_State();

    // 状态迁移时全刷
    if (Task_Mode != last_task_mode)
    {
        Menu_Draw_Static_Frame();
        last_task_mode = Task_Mode;
        last_flag_move = 0xFF;
    }

    // 动态刷新可变指标
    Menu_Update_Dynamic_Data();
}

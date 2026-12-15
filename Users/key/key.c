#include "key.h"
#include "main.h"
#include "tim.h"
#include "oled.h"
#include "usart.h"
#include <string.h>
#include <stdio.h>

 KeyObj key1,key2;

static KeyObj *key_map[] = { &key1, &key2 };
static const uint16_t key_pins[] = { KEY1_Pin, KEY2_Pin };

void Key_Init(void)
{
    key1.state = UNPRESSED;
    key1.pin = KEY1_Pin;
    key1.edge_tick = 0;
    key1.press_tick = 0;
    key1.long_fired = 0;
    key1.pending_short = 0;

    key2.state = UNPRESSED;
    key2.pin = KEY2_Pin;
    key2.edge_tick = 0;
    key2.press_tick = 0;
    key2.long_fired = 0;
    key2.pending_short = 0;

}
//初始化
int pwm1 = 0, pwm2 = 0;

/* 以给定步长调整占空比，并限制在 0 ~ 自动重装值之间 */
static void Key_PwmStep(uint32_t channel, int *value, int delta)
{
    int v = *value + delta;
    int max = (int)__HAL_TIM_GET_AUTORELOAD(&htim2);

    if (v < 0) v = 0;
    if (v > max) v = max;

    *value = v;
    __HAL_TIM_SET_COMPARE(&htim2, channel, (uint32_t)v);
}

void Key_EmitEvent(KeyObj *k, KeyEvent ev)
{
    if (k == &key1) {
        switch (ev) {
        case KEY_EVENT_SHORT:
            Key_PwmStep(TIM_CHANNEL_1, &pwm1, 10);
            break;
        case KEY_EVENT_LONG:
            // key1 长按
            break;
        case KEY_EVENT_DOUBLE:
            // key1 双击
            Key_PwmStep(TIM_CHANNEL_2, &pwm2, 10);
            break;
        default:
            break;
        }
    } else if (k == &key2) {
        switch (ev) {
        case KEY_EVENT_SHORT:
            Key_PwmStep(TIM_CHANNEL_1, &pwm1, -10);
            break;
        case KEY_EVENT_LONG:
            
            break;
        case KEY_EVENT_DOUBLE:
            Key_PwmStep(TIM_CHANNEL_2, &pwm2, -10);
            break;
        default:
            break;
        }
    } 
}
 
    



void Key_Process(KeyObj *k, uint8_t level)  //调用的时候直接填结构体变量位置和引脚电平即可
{
    uint32_t now = timer_ms;

    switch (k->state) {

    case UNPRESSED:
        // 空闲时若检测到按下沿已被 EXTI 置为 DEBOUNCE_DOWN，
        // 由下面的 case 处理；IDLE 本身不做动作
        break;

    case DEBOUNCE_DOWN:
        // 连续 20ms 电平仍为按下，才确认按下
        if (level == 0) {
            if (now - k->edge_tick >= 20) {
                k->state = PRESSED;
                k->press_tick = now;
                k->long_fired = 0;
            }
        } else {
            if (k->pending_short) {
                k->state = WAIT_DOUBLE;   // 回到双击窗口，保留 pending_short
            } else {
                k->state = UNPRESSED;
                k->pending_short = 0;
            }  // 抖动，丢弃
        }
        break;

    case PRESSED:
        // 按住期间检测长按
        if (level == 0) {
            if (!k->long_fired && (now - k->press_tick >= 800)) {  //防止触发两次长按
                k->long_fired = 1;
                k->pending_short = 0;
                Key_EmitEvent(k, KEY_EVENT_LONG);
                   //实际上是按下820毫秒记为长按
                

            }
        } else {
            // 松开沿出现，进入松开消抖
            k->state =DEBOUNCE_UP;
            k->edge_tick = now;
        }
        break;

    case DEBOUNCE_UP:
        if (level != 0) {
            if (now - k->edge_tick >= 20) {
                // 松开已确认
                if (!k->long_fired) {
                    // 未触发长按 → 这是一个短按候选
                    if (k->pending_short) {
                        Key_EmitEvent(k, KEY_EVENT_DOUBLE);
                        // 上一个短按还在双击窗口内 → 双击成立
                        k->pending_short = 0;
                        
                        k->state = UNPRESSED;
                    } else {
                        k->pending_short = 1;
                        k->edge_tick = now;   // 双击窗口起点
                        k->state = WAIT_DOUBLE;
                    }
                } else {
                    // 已经发过长按，松开不再补发短按，长按置零时机是下次判断按下时
                    k->pending_short = 0;
                    k->state = UNPRESSED;
                }
            }
        } else {
            k->state = PRESSED;   // 抖动，回到按住状态
        }
        break;

    case WAIT_DOUBLE:
        // 双击窗口（如 300ms）内没有第二次按下 → 短按成立
        if (now - k->edge_tick >= 300) {
            k->pending_short = 0;
            Key_EmitEvent(k, KEY_EVENT_SHORT);
            k->state = UNPRESSED;
        }
        // 若窗口内又出现按下沿，EXTI 会把 state 置为 DEBOUNCE_DOWN，
        // 第二次按下被确认后，pending_short 仍为 1，松开时即判定 DOUBLE
        break;
    }
}


void HAL_GPIO_EXTI_Callback(uint16_t pin)
{
    uint32_t now = timer_ms;
    uint8_t i;

    for (i = 0; i < sizeof(key_map) / sizeof(key_map[0]); i++) {
        if (pin == key_pins[i]) {
            KeyObj *k = key_map[i];
            uint8_t level = HAL_GPIO_ReadPin(GPIOA, k->pin);

            if (level == 0) {  
                if (k->state == UNPRESSED || k->state == WAIT_DOUBLE){
                    k->edge_tick = now;
                    k->state = DEBOUNCE_DOWN;
                }            // 按下沿
                
            } else {                       // 松开沿
                if (k->state == PRESSED) {
                    k->edge_tick = now;
                    k->state = DEBOUNCE_UP;
                }
            }
            break;
        }
    }
}

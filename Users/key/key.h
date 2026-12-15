#ifndef KEY_H
#define KEY_H
#include <stdint.h>

#define KEY1_Pin        GPIO_PIN_2
#define KEY1_GPIO_Port  GPIOA
#define KEY2_Pin        GPIO_PIN_3
#define KEY2_GPIO_Port  GPIOA
typedef enum {
    UNPRESSED,          // 空闲，等待按下
    DEBOUNCE_DOWN, // 检测到按下沿，等待 20ms 稳定确认
    PRESSED,       // 已确认按下，正在计时（可能短按/长按）
    DEBOUNCE_UP,   // 检测到松开沿，等待 20ms 稳定确认
    WAIT_DOUBLE    // 短按已成立，等待双击窗口
} KeyState;                  // 类型，OK

typedef enum {
    KEY_EVENT_NONE = 0,
    KEY_EVENT_SHORT,
    KEY_EVENT_LONG,
    KEY_EVENT_DOUBLE
} KeyEvent;                 // 类型，OK

typedef struct {
    KeyState state;
    uint16_t      pin;
    uint32_t edge_tick;      // 最近一次边沿的时间戳
    uint32_t press_tick;     // 确认按下的时间戳
    uint8_t  long_fired;     // 本次按住是否已触发过长按
    uint8_t  pending_short;  // 是否有一个待定的短按（用于双击判定），将发生的短按
}KeyObj;                    // 注意：把 key1/key2/key3 从 typedef 里拿掉！

extern KeyObj key1, key2;   // 变量只做 extern 声明


void Key_Init(void);
void Key_Process(KeyObj *k, uint8_t level);
void Key_EmitEvent(KeyObj *k, KeyEvent ev);
void OLED_Line_Center(uint8_t row, const char *s);
#endif
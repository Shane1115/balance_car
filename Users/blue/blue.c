#include "blue.h"
#include "oled.h"
#include "pid.h"

/* 最近一次解析成功的数据，主循环中直接读取 */
volatile KeyData_t      g_key;
volatile JoystickData_t g_joystick;

static UART_HandleTypeDef *s_huart = NULL;

static uint8_t  s_rx_byte;                       /* 单字节接收缓冲 */
static char     s_frame[RX_FRAME_MAX];           /* 组帧缓冲 */
static uint16_t s_idx = 0;
static uint8_t  s_in_frame = 0;                  /* 是否处于帧内 */

/* ---------- 通用：校验首尾 [ ] 并去掉 ---------- */
static uint8_t Frame_Strip(const char *frame, char *buf, size_t buf_size)
{
    size_t len;

    if (!frame || !buf) return 0;

    len = strlen(frame);
    if (len < 3 || frame[0] != '[' || frame[len - 1] != ']')
        return 0;

    if (len - 2 >= buf_size) return 0;

    memcpy(buf, frame + 1, len - 2);
    buf[len - 2] = '\0';
    return 1;
}

/* ---------- 滑杆解析：[slider,名称,数值] ---------- */
uint8_t Slider_Parse(const char *frame, SliderData_t *out)
{
    char buf[RX_FRAME_MAX];
    char *p_type;
    char *comma1;
    char *p_name;
    char *comma2;
    char *p_val;
    char *endp;
    long v;

    if (!out) return 0;
    if (!Frame_Strip(frame, buf, sizeof(buf))) return 0;

    /* 按逗号切分三个字段 */
    p_type = buf;
    comma1 = strchr(p_type, ',');
    if (!comma1) return 0;
    *comma1 = '\0';

    p_name = comma1 + 1;
    comma2 = strchr(p_name, ',');
    if (!comma2) return 0;
    *comma2 = '\0';

    p_val = comma2 + 1;
    if (strchr(p_val, ',')) return 0;   /* 多余字段，判为非法 */

    /* 第一个字段必须固定为 slider */
    if (strcmp(p_type, "slider") != 0) return 0;

    /* 名称长度校验 */
    if (strlen(p_name) == 0 || strlen(p_name) >= sizeof(out->name))
        return 0;

    /* 参数必须是合法整数 */
    endp = NULL;
    v = strtol(p_val, &endp, 10);
    if (endp == p_val || *endp != '\0') return 0;

    strcpy(out->name, p_name);
    out->value = (int)v;
    return 1;
}

/* ---------- 按键解析：[key,按键名,up/down] ---------- */
uint8_t Key_Parse(const char *frame, KeyData_t *out)
{
    char buf[RX_FRAME_MAX];
    char *p_type;
    char *comma1;
    char *p_name;
    char *comma2;
    char *p_state;

    if (!out) return 0;
    if (!Frame_Strip(frame, buf, sizeof(buf))) return 0;

    /* 按逗号切分三个字段 */
    p_type = buf;
    comma1 = strchr(p_type, ',');
    if (!comma1) return 0;
    *comma1 = '\0';

    p_name = comma1 + 1;
    comma2 = strchr(p_name, ',');
    if (!comma2) return 0;
    *comma2 = '\0';

    p_state = comma2 + 1;
    if (strchr(p_state, ',')) return 0; /* 多余字段，判为非法 */

    /* 第一个字段必须固定为 key */
    if (strcmp(p_type, "key") != 0) return 0;

    /* 名称长度校验 */
    if (strlen(p_name) == 0 || strlen(p_name) >= sizeof(out->name))
        return 0;

    /* 状态只能是 up 或 down */
    if (strcmp(p_state, "up") == 0)
        out->state = KEY_STATE_UP;
    else if (strcmp(p_state, "down") == 0)
        out->state = KEY_STATE_DOWN;
    else
        return 0;

    strcpy(out->name, p_name);
    return 1;
}

/* ---------- 摇杆解析：[joystick,左X,左Y,右X,右Y] ---------- */
uint8_t Joystick_Parse(const char *frame, JoystickData_t *out)
{
    char buf[RX_FRAME_MAX];
    char *p_type;
    char *p;
    char *endp;
    long v[4];
    int i;
    JoystickData_t tmp;

    if (!out) return 0;
    if (!Frame_Strip(frame, buf, sizeof(buf))) return 0;

    /* 第一个字段必须固定为 joystick */
    p_type = buf;
    p = strchr(p_type, ',');
    if (!p) return 0;
    *p = '\0';
    if (strcmp(p_type, "joystick") != 0) return 0;

    /* 依次解析 4 个整数，前面 3 个后面必须跟逗号 */
    p = p + 1;
    for (i = 0; i < 4; i++) {
        if (*p == '\0') return 0;

        endp = NULL;
        v[i] = strtol(p, &endp, 10);
        if (endp == p) return 0;

        if (i < 3) {
            if (*endp != ',') return 0;
            p = endp + 1;
        } else {
            if (*endp != '\0') return 0;
        }
    }

    /* 全部校验通过后一次性写入 */
    tmp.lx = (int)v[0];
    tmp.ly = (int)v[1];
    tmp.rx = (int)v[2];
    tmp.ry = (int)v[3];
    *out = tmp;
    return 1;
}

/* ---------- 一帧分发：滑杆 / 按键 / 摇杆 ---------- */
static void Blue_HandleFrame(UART_HandleTypeDef *huart, const char *frame)
{
    SliderData_t   slider;
    KeyData_t      key;
    JoystickData_t joystick;
    char echo[RX_FRAME_MAX + 16];
    int n = -1;

    if (Slider_Parse(frame, &slider)) {
				
			if (strcmp(slider.name, "Kp") ==0) {
				Kp=slider.value / 100.00;
			}
			else if (strcmp(slider.name, "Ki") == 0) {
				Ki=slider.value /100.00;
			}
			else if (strcmp(slider.name, "Kd") == 0) {
				Kd=slider.value /100.00;
			}
			
			
        n = snprintf(echo, sizeof(echo),
                     "slider %s, %d\r\n",
                     slider.name, slider.value);
       
    } else if (Key_Parse(frame, &key)) {
        
        g_key = key;
        n = snprintf(echo, sizeof(echo),
                     "key %s, %s\r\n",
                     key.name,
                     (key.state == KEY_STATE_DOWN) ? "down" : "up");
    } else if (Joystick_Parse(frame, &joystick)) {
        
        g_joystick = joystick;
        n = snprintf(echo, sizeof(echo),
                     "joystick %d, %d, %d, %d\r\n",
                     joystick.lx, joystick.ly, joystick.rx, joystick.ry);
    }

    if (n > 0) {
        if (n > (int)sizeof(echo)) n = (int)sizeof(echo);
        HAL_UART_Transmit(huart, (uint8_t *)echo, (uint16_t)n, 100);
//        OLED_ShowString_F8X16(0, 0, (uint8_t *)echo);
    } else {
        const char *err = "ERR\r\n";
        HAL_UART_Transmit(huart, (uint8_t *)err, 5, 100);
    }
}

/* ---------- 启动接收 ---------- */
void Slider_Init(UART_HandleTypeDef *huart)
{
    s_huart   = huart;
    s_idx     = 0;
    s_in_frame = 0;
    HAL_UART_Receive_IT(s_huart, &s_rx_byte, 1);
}

/* ---------- 中断回调（逐字节组帧） ---------- */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    char c;

    if (s_huart == NULL || huart->Instance != s_huart->Instance) return;

    c = (char)s_rx_byte;

    if (c == '[') {
        /* 帧起始，丢弃之前所有杂散数据 */
        s_in_frame = 1;
        s_idx = 0;
        s_frame[s_idx++] = c;
    } else if (s_in_frame) {
        if (s_idx < RX_FRAME_MAX - 1) {
            s_frame[s_idx++] = c;

            if (c == ']') {                  /* 帧结束 */
                s_frame[s_idx] = '\0';

                Blue_HandleFrame(huart, s_frame);

                s_in_frame = 0;
                s_idx      = 0;
            }
        } else {
            /* 溢出，复位状态等待下一次 '[' */
            s_in_frame = 0;
            s_idx      = 0;
        }
    }

    /* 重新开启接收，形成持续中断接收 */
    HAL_UART_Receive_IT(huart, &s_rx_byte, 1);
}

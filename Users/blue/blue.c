#include "blue.h"
#include "oled.h"

static UART_HandleTypeDef *s_huart = NULL;

static uint8_t  s_rx_byte;                       /* ���ֽڽ��ջ��� */
static char     s_frame[RX_FRAME_MAX];           /* ��֡���� */
static uint16_t s_idx = 0;
static uint8_t  s_in_frame = 0;                  /* �Ƿ���֡�� */

/* ---------- ֡���� ---------- */
uint8_t Slider_Parse(const char *frame, SliderData_t *out)
{
    if (!frame || !out) return 0;  //���û�д��룬����

    size_t len = strlen(frame);
    if (len < 3 || frame[0] != '[' || frame[len - 1] != ']')
        return 0;   
		//��Ч�����Ȳ��������ǡ���

    /* ȥ����β [ ]���õ� "slider,name,value" */
    char buf[RX_FRAME_MAX];
    if (len - 2 >= sizeof(buf)) return 0;
    memcpy(buf, frame + 1, len - 2);
		//��ȥ�����ĵ�һ���ַ���ʼ��ֵ��buf����ֵlen-2��ȥ����β�ĳ���
    buf[len - 2] = '\0';

    /* �������з������ֶ� */
    char *p_type = buf;
    char *comma1 = strchr(p_type, ',');
		//����p_type�ĵ�һ��������ָ��
    if (!comma1) return 0;
    *comma1 = '\0';
		//���û�м�����
    char *p_name = comma1 + 1;
    char *comma2 = strchr(p_name, ',');
    if (!comma2) return 0;
    *comma2 = '\0';
	  //strchr������ָ�룬����p_name����Ҫ�ظ�����

    char *p_val = comma2 + 1;
    if (strchr(p_val, ',')) return 0;   /* �����ֶΣ���Ϊ�Ƿ� */
		//���ܳ��ֵ���������

    /* ��һ���ֶα���̶�Ϊ slider */
    if (strcmp(p_type, "slider") != 0) return 0;

    /* ���Ƴ���У�� + ���� */
    if (strlen(p_name) == 0 || strlen(p_name) >= sizeof(out->name))
        return 0;
    strcpy(out->name, p_name);

    /* ���������ǺϷ����� */
    char *endp = NULL;
    long v = strtol(p_val, &endp, 10);
		//long��Ϊ����߼����ԣ����p_val,��������10���ƣ���������ָ��ֵ
    if (endp == p_val || *endp != '\0') return 0;
    out->value = (int)v;
		//ת��������Ϊvalue������int

    return 1;
}
/* ---------- �������� ---------- */
void Slider_Init(UART_HandleTypeDef *huart)
{
    s_huart   = huart;
    s_idx     = 0;
    s_in_frame = 0;
    HAL_UART_Receive_IT(s_huart, &s_rx_byte, 1);
}
//���������õ�ʱ��Ҫ���Σ������ĸ�uart

/* ---------- �жϻص������ֽ���֡�� ---------- */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance != s_huart->Instance) return;

    char c = (char)s_rx_byte;

    if (c == '[') {
        /* ֡��ʼ������֮ǰ������ɢ���� */
        s_in_frame = 1;
        s_idx = 0;
        s_frame[s_idx++] = c;
    } else if (s_in_frame) {
        if (s_idx < RX_FRAME_MAX - 1) {
            s_frame[s_idx++] = c;

            if (c == ']') {                       /* ֡���� */
                s_frame[s_idx] = '\0';

                SliderData_t data;
							
                if (Slider_Parse(s_frame, &data)) {
										oled_flag=1;
                    /* ���Ը����ͷ� */
                    char echo[RX_FRAME_MAX + 16];
                    int n = snprintf(echo, sizeof(echo),
                                     "slider %s, %d\r\n",
                                     data.name, data.value);
										//snprintf�ķ���ֵ�Ǹ��Ƴ���
										//���ø��ƺ���strnpy��strcpy��memcpy��snprintf
                    HAL_UART_Transmit(huart, (uint8_t *)echo,
                                      (uint16_t)n, 100);
										OLED_ShowString_F8X16(0, 0, (uint8_t *)echo);
                } else {
                    /* �Ƿ�֡����ѡ�����Դ�����ʾ */
                    const char *err = "ERR\r\n";
                    HAL_UART_Transmit(huart, (uint8_t *)err, 5, 100);
                }
                s_in_frame = 0;
                s_idx      = 0;
            }
        } else {
            /* �������λ״̬�ȴ���һ�� '[' */
            s_in_frame = 0;
            s_idx      = 0;
        }
    }

    /* ���¿������գ��γɳ����жϽ��� */
    HAL_UART_Receive_IT(huart, &s_rx_byte, 1);
}
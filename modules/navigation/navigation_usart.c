#include "navigation_usart.h"
#include "bsp_usart.h"
#include "daemon.h"
#include "bsp_log.h"
#include "string.h"

static Navigation_Ctrl_s navigation_ctrl[2];
static uint8_t navigation_init_flag = 0;

static USARTInstance *navigation_usart_instance;
static DaemonInstance *navigation_daemon_instance;

static uint8_t navigation_parse_buf[NAVIGATION_FRAME_SIZE];
static uint8_t navigation_parse_idx = 0;
static uint32_t navigation_frame_count = 0;
static uint32_t navigation_error_count = 0;


/**
 * @brief 校验和函数
 * 
 * @param packet 控制帧
 * @return uint16_t 
 */
static uint16_t NavigationCalcChecksum(const uint8_t *packet)
{
    uint16_t checksum = 0;

    for (uint8_t i = 0; i < NAVIGATION_CHECKSUM_CALC_LEN; i++)
        checksum += packet[i];

    return checksum;
}

static uint16_t NavigationReadU16LE(const uint8_t *data)
{
    return (uint16_t)data[0] | ((uint16_t)data[1] << 8);
}

static float NavigationReadFloatLE(const uint8_t *data)
{
    uint32_t raw = (uint32_t)data[0] |
                   ((uint32_t)data[1] << 8) |
                   ((uint32_t)data[2] << 16) |
                   ((uint32_t)data[3] << 24);
    float value;

    memcpy(&value, &raw, sizeof(value));
    return value;
}

static void NavigationSetError(Navigation_Status_e status)
{
    navigation_ctrl[NAVIGATION_TEMP].status = status;
    navigation_ctrl[NAVIGATION_TEMP].error_count = ++navigation_error_count;
}

static uint8_t NavigationSpeedIsLegal(float vx, float vy, float vz)
{
    if (!(vx >= NAVIGATION_SPEED_MIN_MPS && vx <= NAVIGATION_SPEED_MAX_MPS))
        return 0;
    if (!(vy >= NAVIGATION_SPEED_MIN_MPS && vy <= NAVIGATION_SPEED_MAX_MPS))
        return 0;
    if (!(vz >= -NAVIGATION_RESERVED_VZ_ABS_LIMIT && vz <= NAVIGATION_RESERVED_VZ_ABS_LIMIT))
        return 0;

    return 1;
}

static void NavigationResetParser(void)
{
    navigation_parse_idx = 0;
}

static void NavigationResyncParser(void)
{
    for (uint8_t i = 1; i < NAVIGATION_FRAME_SIZE; i++)
    {
        if (navigation_parse_buf[i] == NAVIGATION_FRAME_HEADER)
        {
            uint8_t remain_len = NAVIGATION_FRAME_SIZE - i;

            memmove(navigation_parse_buf, &navigation_parse_buf[i], remain_len);
            navigation_parse_idx = remain_len;
            return;
        }
    }

    NavigationResetParser();
}

static void NavigationAcceptFrame(const uint8_t *packet, float vx, float vy, float vz, uint16_t checksum)
{
    navigation_ctrl[NAVIGATION_LAST] = navigation_ctrl[NAVIGATION_TEMP];

    navigation_ctrl[NAVIGATION_TEMP].vx = vx;
    navigation_ctrl[NAVIGATION_TEMP].vy = vy;
    navigation_ctrl[NAVIGATION_TEMP].vz = vz;
    navigation_ctrl[NAVIGATION_TEMP].checksum = checksum;
    navigation_ctrl[NAVIGATION_TEMP].status = NAVIGATION_STATUS_OK;
    navigation_ctrl[NAVIGATION_TEMP].frame_count = ++navigation_frame_count;
    navigation_ctrl[NAVIGATION_TEMP].error_count = navigation_error_count;

    (void)packet;
    DaemonReload(navigation_daemon_instance);
}

/**
 * @brief 导航串口控制帧解析解析函数
 * 
 * @param packet ROS上位机发送的控制帧
 * @return uint8_t 
 */
static uint8_t NavigationDecodeFrame(const uint8_t *packet)
{
    uint16_t checksum_calc;
    uint16_t checksum_recv;
    float vx;
    float vy;
    float vz;

    if (packet[0] != NAVIGATION_FRAME_HEADER)
    {
        NavigationSetError(NAVIGATION_STATUS_FRAME_ERROR);
        return 0;
    }

    checksum_calc = NavigationCalcChecksum(packet);
    checksum_recv = NavigationReadU16LE(&packet[13]);
    if (checksum_calc != checksum_recv)
    {
        NavigationSetError(NAVIGATION_STATUS_CHECKSUM_ERROR);
        return 0;
    }

    vx = NavigationReadFloatLE(&packet[1]);
    vy = NavigationReadFloatLE(&packet[5]);
    vz = NavigationReadFloatLE(&packet[9]);
    if (!NavigationSpeedIsLegal(vx, vy, vz))
    {
        NavigationSetError(NAVIGATION_STATUS_ILLEGAL_CMD);
        return 0;
    }

    NavigationAcceptFrame(packet, vx, vy, vz, checksum_recv);
    return 1;
}

static void NavigationParseByte(uint8_t data)
{
    if (navigation_parse_idx == 0)
    {
        if (data != NAVIGATION_FRAME_HEADER)
        {
            NavigationSetError(NAVIGATION_STATUS_FRAME_ERROR);
            return;
        }
    }

    navigation_parse_buf[navigation_parse_idx++] = data;

    if (navigation_parse_idx < NAVIGATION_FRAME_SIZE)
        return;

    if (NavigationDecodeFrame(navigation_parse_buf))
        NavigationResetParser();
    else
        NavigationResyncParser();
}

/**
 * @brief 导航串口接收回调
 * 
 */
static void NavigationRxCallback(void)
{
    uint16_t recv_len = navigation_usart_instance->recv_len;

    if (recv_len == 0 || recv_len > NAVIGATION_RX_BUFFER_SIZE)
    {
        NavigationSetError(NAVIGATION_STATUS_LENGTH_ERROR);
        NavigationResetParser();
        return;
    }

    for (uint16_t i = 0; i < recv_len; i++)
        NavigationParseByte(navigation_usart_instance->recv_buff[i]);
}

/**
 * @brief 导航串口接受丢失回调函数
 * 
 * @param id 
 */
static void NavigationLostCallback(void *id)
{
    (void)id;
    memset(navigation_ctrl, 0, sizeof(navigation_ctrl));
    navigation_ctrl[NAVIGATION_TEMP].status = NAVIGATION_STATUS_TIMEOUT;
    navigation_ctrl[NAVIGATION_LAST].status = NAVIGATION_STATUS_TIMEOUT;
    NavigationResetParser();
    USARTServiceInit(navigation_usart_instance);
    LOGWARNING("[navigation] navigation usart lost");
}


/**
 * @brief 导航串口初始化函数
 * 
 * @param navigation_usart_handle usart句柄
 * @return Navigation_Ctrl_s* 
 */
Navigation_Ctrl_s *NavigationUSARTInit(UART_HandleTypeDef *navigation_usart_handle)
{
    USART_Init_Config_s conf;

    memset(navigation_ctrl, 0, sizeof(navigation_ctrl));
    navigation_ctrl[NAVIGATION_TEMP].status = NAVIGATION_STATUS_OFFLINE;
    navigation_ctrl[NAVIGATION_LAST].status = NAVIGATION_STATUS_OFFLINE;

    conf.module_callback = NavigationRxCallback;
    conf.usart_handle = navigation_usart_handle;
    conf.recv_buff_size = NAVIGATION_RX_BUFFER_SIZE;
    navigation_usart_instance = USARTRegister(&conf);

    Daemon_Init_Config_s daemon_conf = {
        .reload_count = NAVIGATION_OFFLINE_RELOAD_COUNT,
        .callback = NavigationLostCallback,
        .owner_id = NULL,
    };
    navigation_daemon_instance = DaemonRegister(&daemon_conf);

    navigation_init_flag = 1;
    return navigation_ctrl;
}

uint8_t NavigationUSARTIsOnline(void)
{
    if (navigation_init_flag)
        return DaemonIsOnline(navigation_daemon_instance);
    return 0;
}


/**
 * @brief 获取当前导航串口modules的状态
 * 
 * @return Navigation_Status_e 
 */
Navigation_Status_e NavigationUSARTGetStatus(void)
{
    return navigation_ctrl[NAVIGATION_TEMP].status;
}

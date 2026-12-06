#include "telemetry.h"
#include "app.h"
#include "board.h"
#include <stdio.h>

/* 用printf格式化规则产生SWV文本，分批非阻塞写ITM。
 * 不调用ITM_SendChar的等待循环，未连接调试器也不会阻塞电机控制。
 */
static char frame[320];
static uint32_t frame_length;
static uint32_t frame_position;
static uint32_t last_frame;

static uint8_t trace_enabled(void)
{
    return (uint8_t)((CoreDebug->DEMCR & CoreDebug_DEMCR_TRCENA_Msk) &&
        (ITM->TCR & ITM_TCR_ITMENA_Msk) && (ITM->TER & 1u));
}

void Telemetry_Init(void)
{
    frame_length=0u;
    frame_position=0u;
    last_frame=0u;
}

void Telemetry_Task(uint32_t now)
{
    uint32_t budget=32u;
    if ((uint32_t)(now-last_frame) >= APP_TELEMETRY_INTERVAL_MS) {
        int length;
        AppMonitor m=g_monitor;
        last_frame=now;
        if (frame_position<frame_length) g_monitor.swv_dropped_frames++;
        length=snprintf(frame,sizeof(frame),
            "t=%lu dir=%lu req=%lu adc=%lu cmd=%lu/1000 pinPWM=%lu/1000 "
            "T_us=%lu H_us=%lu f_mHz=%lu enc_duty=%lu/1000 RPM=%lu.%03lu "
            "edges=%lu ovf=%lu valid=%lu/%lu inhibit=%lu fault=%lu\r\n",
            (unsigned long)now,(unsigned long)m.direction_applied,(unsigned long)m.direction_requested,
            (unsigned long)m.adc_raw,(unsigned long)m.duty_command_permille,(unsigned long)m.pwm_high_permille,
            (unsigned long)m.encoder_period_us,(unsigned long)m.encoder_high_us,
            (unsigned long)m.encoder_frequency_millihz,(unsigned long)m.encoder_duty_permille,
            (unsigned long)(m.output_rpm_milli/1000u),(unsigned long)(m.output_rpm_milli%1000u),
            (unsigned long)m.encoder_rising_edges,(unsigned long)m.tim3_overflows,
            (unsigned long)m.encoder_period_valid,(unsigned long)m.encoder_duty_valid,
            (unsigned long)m.startup_inhibit,(unsigned long)m.fault_code);
        frame_length=length>0 ? (uint32_t)length : 0u;
        if (frame_length>=sizeof(frame)) frame_length=sizeof(frame)-1u;
        frame_position=0u;
    }
    if (!trace_enabled()) {
        frame_position=frame_length;
        return;
    }
    while (budget-- && frame_position<frame_length) {
        if (ITM->PORT[0].u32==0u) break;
        ITM->PORT[0].u8=(uint8_t)frame[frame_position++];
    }
}

#include "control_core.h"
#include "encoder_core.h"

typedef struct { uint32_t id, actual, expected; } Failure;
volatile uint32_t test_count;
volatile uint32_t test_failures;
volatile uint32_t test_done;
volatile Failure failure_log[24];

static void check(uint32_t actual,uint32_t expected)
{
    test_count++;
    if (actual!=expected) {
        if (test_failures<24u) {
            failure_log[test_failures].id=test_count;
            failure_log[test_failures].actual=actual;
            failure_log[test_failures].expected=expected;
        }
        test_failures++;
    }
}

static void test_drive(void)
{
    DrivePlan p;
    MotorControl s;
    uint32_t i;
    uint16_t previous=0u;
    check(Control_AdcToPermille(0u),0u);
    check(Control_AdcToPermille(81u),0u);
    check(Control_AdcToPermille(2048u),500u);
    check(Control_AdcToPermille(4095u),1000u);
    check(Control_AdcToPermille(65535u),1000u);
    p=Control_MakeDrivePlan(MOTOR_FORWARD,250u,4200u);
    check(p.compare_ticks,1050u); check(p.direction_pin,0u);
    p=Control_MakeDrivePlan(MOTOR_REVERSE,250u,4200u);
    check(p.compare_ticks,3150u); check(p.direction_pin,1u);
    p=Control_MakeDrivePlan(MOTOR_REVERSE,1000u,4200u);
    check(p.compare_ticks,0u); check(p.direction_pin,1u);
    p=Control_MakeDrivePlan(MOTOR_REVERSE,0u,4200u);
    check(p.compare_ticks,0u); check(p.direction_pin,0u); check(p.direction,MOTOR_STOP);
    p=Control_MakeDrivePlan(MOTOR_FORWARD,1200u,4200u); check(p.compare_ticks,4200u);
    p=Control_MakeDrivePlan(MOTOR_FORWARD,500u,0u); check(p.direction,MOTOR_STOP);
    MotorControl_Init(&s);
    check(MotorControl_Update(&s,0u,500u,1u),MOTOR_STOP);
    MotorControl_Request(&s,MOTOR_FORWARD);
    check(MotorControl_Update(&s,1u,500u,0u),MOTOR_STOP);
    check(MotorControl_Update(&s,2u,500u,1u),MOTOR_FORWARD);
    MotorControl_Request(&s,MOTOR_REVERSE);
    check(MotorControl_Update(&s,10u,500u,1u),MOTOR_STOP);
    check(MotorControl_Update(&s,209u,500u,1u),MOTOR_STOP);
    check(MotorControl_Update(&s,210u,500u,1u),MOTOR_REVERSE);
    check(MotorControl_Update(&s,211u,0u,1u),MOTOR_STOP);
    MotorControl_Request(&s,MOTOR_FORWARD);
    check(MotorControl_Update(&s,212u,500u,1u),MOTOR_STOP);
    check(MotorControl_Update(&s,411u,500u,1u),MOTOR_FORWARD);
    MotorControl_Request(&s,MOTOR_STOP);
    check(MotorControl_Update(&s,412u,500u,1u),MOTOR_STOP);
    MotorControl_Request(&s,(MotorDirection)99);
    check(s.requested,MOTOR_STOP);
    MotorControl_Request(&s,(MotorDirection)-1);
    check(s.requested,MOTOR_STOP);
    MotorControl_Init(&s);
    MotorControl_Request(&s,MOTOR_FORWARD);
    check(MotorControl_Update(&s,0xFFFFFF00u,500u,1u),MOTOR_FORWARD);
    MotorControl_Request(&s,MOTOR_REVERSE);
    check(MotorControl_Update(&s,0xFFFFFF80u,500u,1u),MOTOR_STOP);
    check(MotorControl_Update(&s,0x00000048u,500u,1u),MOTOR_REVERSE);

    /* Exhaust the actual 12-bit ADC range and all supported duty commands. */
    for (i=0u; i<=4095u; ++i) {
        uint16_t value=Control_AdcToPermille(i);
        check((uint32_t)(value>=previous && value<=1000u),1u);
        previous=value;
    }
    for (i=1u; i<=1000u; ++i) {
        DrivePlan forward=Control_MakeDrivePlan(MOTOR_FORWARD,(uint16_t)i,4200u);
        DrivePlan reverse=Control_MakeDrivePlan(MOTOR_REVERSE,(uint16_t)i,4200u);
        check(forward.compare_ticks+reverse.compare_ticks,4200u);
        check((uint32_t)(forward.compare_ticks<=4200u && reverse.compare_ticks<=4200u),1u);
        check(forward.direction_pin,0u);
        check(reverse.direction_pin,1u);
    }
    p=Control_MakeDrivePlan(MOTOR_FORWARD,1000u,65536u);
    check(p.compare_ticks,65536u);
    p=Control_MakeDrivePlan((MotorDirection)99,500u,4200u);
    check(p.direction,MOTOR_STOP);
    p=Control_MakeDrivePlan(MOTOR_STOP,1000u,4200u);
    check(p.compare_ticks,0u);
    MotorControl_Init(&s);
    MotorControl_Request(&s,MOTOR_FORWARD);
    check(MotorControl_Update(&s,0u,500u,1u),MOTOR_FORWARD);
    check(MotorControl_Update(&s,1u,500u,0u),MOTOR_STOP);
    check(MotorControl_Update(&s,2u,500u,0u),MOTOR_STOP);
    MotorControl_Request(&s,MOTOR_REVERSE);
    check(MotorControl_Update(&s,200u,500u,1u),MOTOR_STOP);
    check(MotorControl_Update(&s,201u,500u,1u),MOTOR_REVERSE);
}

static void test_buttons(void)
{
    ButtonFilter b;
    ButtonFilter_Init(&b,1u);
    ButtonFilter_Edge(&b,0u,10u);
    check(ButtonFilter_Poll(&b,0u,34u),0u);
    check(ButtonFilter_Poll(&b,0u,35u),1u);
    check(ButtonFilter_Poll(&b,0u,100u),0u);
    ButtonFilter_Edge(&b,1u,101u);
    check(ButtonFilter_Poll(&b,1u,126u),2u);
    ButtonFilter_Edge(&b,0u,200u);
    ButtonFilter_Edge(&b,1u,205u);
    check(ButtonFilter_Poll(&b,1u,230u),0u);
    ButtonFilter_Init(&b,0u);
    ButtonFilter_Edge(&b,1u,0xFFFFFFF0u);
    check(ButtonFilter_Poll(&b,1u,9u),1u);
}

static void test_encoder(void)
{
    EncoderCore s;
    EncoderResult r;
    EncoderCore_Init(&s);
    r=EncoderCore_Calculate(&s,0u); check(r.period_valid,0u);
    EncoderCore_Rising(&s,100u,0u);
    r=EncoderCore_Calculate(&s,0u); check(r.period_valid,0u);
    EncoderCore_Falling(&s,5100u);
    EncoderCore_Rising(&s,10100u,10u);
    r=EncoderCore_Calculate(&s,10u);
    check(r.period_us,10000u); check(r.high_us,5000u);
    check(r.frequency_millihz,100000u); check(r.duty_permille,500u);
    check(r.rpm_milli,18182u); check(s.rising_edges,2u);
    r=EncoderCore_Calculate(&s,10010u); check(r.period_valid,1u);
    r=EncoderCore_Calculate(&s,10011u); check(r.period_valid,0u); check(r.rpm_milli,0u);
    EncoderCore_Init(&s);
    EncoderCore_Rising(&s,0xFFFFFF00u,0xFFFFFFF0u);
    EncoderCore_Falling(&s,0x00001288u);
    EncoderCore_Rising(&s,0x00002610u,0x00000000u);
    r=EncoderCore_Calculate(&s,1u);
    check(r.period_us,10000u); check(r.high_us,5000u); check(r.duty_permille,500u);
    EncoderCore_Init(&s);
    EncoderCore_Rising(&s,10u,0u);
    EncoderCore_Rising(&s,10u,0u);
    r=EncoderCore_Calculate(&s,0u); check(r.period_valid,0u);
    EncoderCore_Rising(&s,10010u,10u);
    r=EncoderCore_Calculate(&s,10u); check(r.period_valid,1u); check(r.duty_valid,0u);
    EncoderCore_Falling(&s,20011u);
    EncoderCore_Rising(&s,20010u,20u);
    r=EncoderCore_Calculate(&s,20u); check(r.duty_valid,0u);
    EncoderCore_Init(&s);
    EncoderCore_Rising(&s,100u,0u);
    EncoderCore_Falling(&s,5000100u);
    EncoderCore_Rising(&s,10000100u,10000u);
    r=EncoderCore_Calculate(&s,10000u);
    check(r.period_valid,1u); check(r.frequency_millihz,100u); check(r.rpm_milli,18u);
    check(EncoderCore_MinimumRpmMicro(),18182u);
    EncoderCore_Rising(&s,20000101u,20001u);
    r=EncoderCore_Calculate(&s,20001u); check(r.period_valid,0u);
    check(EncoderCore_ExtendCapture(0x10000u,100u,0u),0x10064u);
    check(EncoderCore_ExtendCapture(0x10000u,100u,1u),0x20064u);
    check(EncoderCore_ExtendCapture(0x10000u,65000u,1u),0x1FDE8u);
    check(EncoderCore_ExtendCapture(0xFFFF0000u,100u,1u),100u);

    /* Invalid widths must not suppress valid rising-edge RPM measurements. */
    EncoderCore_Init(&s);
    EncoderCore_Falling(&s,100u);
    check(s.have_fall,0u);
    EncoderCore_Rising(&s,100u,0u);
    EncoderCore_Falling(&s,100u);
    EncoderCore_Rising(&s,10100u,10u);
    r=EncoderCore_Calculate(&s,10u);
    check(r.period_valid,1u); check(r.duty_valid,0u); check(r.rpm_milli,18182u);
    EncoderCore_Falling(&s,20100u);
    EncoderCore_Rising(&s,20100u,20u);
    r=EncoderCore_Calculate(&s,20u);
    check(r.period_valid,1u); check(r.duty_valid,0u);
    EncoderCore_Init(&s);
    EncoderCore_Rising(&s,100u,0u);
    EncoderCore_Rising(&s,101u,0u);
    r=EncoderCore_Calculate(&s,0u); check(r.period_valid,0u);
    EncoderCore_Rising(&s,103u,1u);
    r=EncoderCore_Calculate(&s,1u);
    check(r.period_valid,1u); check(r.rpm_milli,90909091u);
    EncoderCore_Init(&s);
    EncoderCore_Rising(&s,100u,0u);
    EncoderCore_Rising(&s,10000101u,10000u);
    r=EncoderCore_Calculate(&s,10000u); check(r.period_valid,0u);
    EncoderCore_Rising(&s,10010101u,10010u);
    r=EncoderCore_Calculate(&s,10010u); check(r.rpm_milli,18182u);
    r=EncoderCore_Calculate(&s,20011u); check(r.rpm_milli,0u);
    EncoderCore_Init(&s);
    EncoderCore_Rising(&s,65000u,0xFFFFFFF0u);
    EncoderCore_Falling(&s,65536u);
    EncoderCore_Rising(&s,66000u,0xFFFFFFF1u);
    r=EncoderCore_Calculate(&s,0x00000010u);
    check(r.period_us,1000u); check(r.high_us,536u); check(r.rpm_milli,181818u);
    r=EncoderCore_Calculate(&s,0x00002702u); check(r.period_valid,0u);
    check(EncoderCore_ExtendCapture(0x10000u,0x8000u,1u),0x18000u);
}

int main(void)
{
    test_drive();
    test_buttons();
    test_encoder();
    test_done=1u;
    while (1) { }
}

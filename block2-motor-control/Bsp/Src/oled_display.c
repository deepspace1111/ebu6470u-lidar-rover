#include "peripherals.h"

#define OLED_SCL_PIN GPIO_PIN_8
#define OLED_SDA_PIN GPIO_PIN_9
#define OLED_PORT GPIOB
#define OLED_ADDRESS 0x3Cu

static uint32_t next_refresh_ms;
static uint8_t oled_ready;

static void I2cDelay(void)
{
    volatile uint32_t i;
    for (i=0u;i<28u;i++) __NOP();
}

static void Scl(uint8_t high)
{
    HAL_GPIO_WritePin(OLED_PORT,OLED_SCL_PIN,high ? GPIO_PIN_SET : GPIO_PIN_RESET);
    I2cDelay();
}

static void Sda(uint8_t high)
{
    HAL_GPIO_WritePin(OLED_PORT,OLED_SDA_PIN,high ? GPIO_PIN_SET : GPIO_PIN_RESET);
    I2cDelay();
}

static void Start(void)
{
    Sda(1u); Scl(1u); Sda(0u); Scl(0u);
}

static void Stop(void)
{
    Sda(0u); Scl(1u); Sda(1u);
}

static uint8_t WriteByte(uint8_t value)
{
    uint8_t bit;
    uint8_t ack;
    for (bit=0u;bit<8u;bit++) {
        Sda((uint8_t)((value & 0x80u)!=0u));
        Scl(1u); Scl(0u);
        value <<= 1u;
    }
    Sda(1u);
    Scl(1u);
    ack=(uint8_t)(HAL_GPIO_ReadPin(OLED_PORT,OLED_SDA_PIN)==GPIO_PIN_RESET);
    Scl(0u);
    return ack;
}

static uint8_t Begin(uint8_t control)
{
    Start();
    if (!WriteByte((uint8_t)(OLED_ADDRESS<<1u))) { Stop(); return 0u; }
    if (!WriteByte(control)) { Stop(); return 0u; }
    return 1u;
}

static uint8_t Command(uint8_t command)
{
    uint8_t ok=Begin(0x00u);
    if (ok) ok=WriteByte(command);
    Stop();
    return ok;
}

static void Glyph(char c, uint8_t out[5])
{
    uint8_t i;
    static const uint8_t digits[10][5]={
        {0x3Eu,0x51u,0x49u,0x45u,0x3Eu},{0x00u,0x42u,0x7Fu,0x40u,0x00u},
        {0x42u,0x61u,0x51u,0x49u,0x46u},{0x21u,0x41u,0x45u,0x4Bu,0x31u},
        {0x18u,0x14u,0x12u,0x7Fu,0x10u},{0x27u,0x45u,0x45u,0x45u,0x39u},
        {0x3Cu,0x4Au,0x49u,0x49u,0x30u},{0x01u,0x71u,0x09u,0x05u,0x03u},
        {0x36u,0x49u,0x49u,0x49u,0x36u},{0x06u,0x49u,0x49u,0x29u,0x1Eu}
    };
    if (c>='0' && c<='9') { for(i=0u;i<5u;i++) out[i]=digits[(uint8_t)(c-'0')][i]; return; }
    for(i=0u;i<5u;i++) out[i]=0u;
    switch(c) {
    case 'A': {uint8_t g[5]={0x7Eu,0x11u,0x11u,0x11u,0x7Eu}; for(i=0u;i<5u;i++)out[i]=g[i];} break;
    case 'C': {uint8_t g[5]={0x3Eu,0x41u,0x41u,0x41u,0x22u}; for(i=0u;i<5u;i++)out[i]=g[i];} break;
    case 'D': {uint8_t g[5]={0x7Fu,0x41u,0x41u,0x22u,0x1Cu}; for(i=0u;i<5u;i++)out[i]=g[i];} break;
    case 'E': {uint8_t g[5]={0x7Fu,0x49u,0x49u,0x49u,0x41u}; for(i=0u;i<5u;i++)out[i]=g[i];} break;
    case 'F': {uint8_t g[5]={0x7Fu,0x09u,0x09u,0x09u,0x01u}; for(i=0u;i<5u;i++)out[i]=g[i];} break;
    case 'G': {uint8_t g[5]={0x3Eu,0x41u,0x49u,0x49u,0x7Au}; for(i=0u;i<5u;i++)out[i]=g[i];} break;
    case 'I': {uint8_t g[5]={0x00u,0x41u,0x7Fu,0x41u,0x00u}; for(i=0u;i<5u;i++)out[i]=g[i];} break;
    case 'K': {uint8_t g[5]={0x7Fu,0x08u,0x14u,0x22u,0x41u}; for(i=0u;i<5u;i++)out[i]=g[i];} break;
    case 'M': {uint8_t g[5]={0x7Fu,0x02u,0x0Cu,0x02u,0x7Fu}; for(i=0u;i<5u;i++)out[i]=g[i];} break;
    case 'N': {uint8_t g[5]={0x7Fu,0x04u,0x08u,0x10u,0x7Fu}; for(i=0u;i<5u;i++)out[i]=g[i];} break;
    case 'O': {uint8_t g[5]={0x3Eu,0x41u,0x41u,0x41u,0x3Eu}; for(i=0u;i<5u;i++)out[i]=g[i];} break;
    case 'P': {uint8_t g[5]={0x7Fu,0x09u,0x09u,0x09u,0x06u}; for(i=0u;i<5u;i++)out[i]=g[i];} break;
    case 'R': {uint8_t g[5]={0x7Fu,0x09u,0x19u,0x29u,0x46u}; for(i=0u;i<5u;i++)out[i]=g[i];} break;
    case 'S': {uint8_t g[5]={0x46u,0x49u,0x49u,0x49u,0x31u}; for(i=0u;i<5u;i++)out[i]=g[i];} break;
    case 'T': {uint8_t g[5]={0x01u,0x01u,0x7Fu,0x01u,0x01u}; for(i=0u;i<5u;i++)out[i]=g[i];} break;
    case 'V': {uint8_t g[5]={0x1Fu,0x20u,0x40u,0x20u,0x1Fu}; for(i=0u;i<5u;i++)out[i]=g[i];} break;
    case 'W': {uint8_t g[5]={0x3Fu,0x40u,0x38u,0x40u,0x3Fu}; for(i=0u;i<5u;i++)out[i]=g[i];} break;
    case ':': out[1]=0x36u; out[2]=0x36u; break;
    case '.': out[2]=0x60u; out[3]=0x60u; break;
    case '%': {uint8_t g[5]={0x23u,0x13u,0x08u,0x64u,0x62u}; for(i=0u;i<5u;i++)out[i]=g[i];} break;
    default: break;
    }
}

static void Line(uint8_t page, const char *text)
{
    uint8_t columns=0u;
    uint8_t glyph[5];
    uint8_t i;
    Command((uint8_t)(0xB0u+page));
    Command(0x00u);
    Command(0x10u);
    if (!Begin(0x40u)) return;
    while (*text && columns<=120u) {
        Glyph(*text++,glyph);
        for(i=0u;i<5u;i++) WriteByte(glyph[i]);
        WriteByte(0x00u);
        columns=(uint8_t)(columns+6u);
    }
    while(columns<128u) { WriteByte(0x00u); columns++; }
    Stop();
}

static void U32(char *dst, uint32_t value, uint8_t width)
{
    uint8_t i;
    for(i=0u;i<width;i++) { dst[width-1u-i]=(char)('0'+value%10u); value/=10u; }
    dst[width]='\0';
}

uint8_t Oled_Init(void)
{
    GPIO_InitTypeDef gpio={0};
    static const uint8_t init[]={0xAEu,0x20u,0x02u,0xB0u,0xC8u,0x00u,0x10u,0x40u,
        0x81u,0x7Fu,0xA1u,0xA6u,0xA8u,0x3Fu,0xA4u,0xD3u,0x00u,0xD5u,0x80u,
        0xD9u,0xF1u,0xDAu,0x12u,0xDBu,0x40u,0x8Du,0x14u,0xAFu};
    uint32_t i;
    __HAL_RCC_GPIOB_CLK_ENABLE();
    gpio.Pin=OLED_SCL_PIN|OLED_SDA_PIN;
    gpio.Mode=GPIO_MODE_OUTPUT_OD;
    gpio.Pull=GPIO_PULLUP;
    gpio.Speed=GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(OLED_PORT,&gpio);
    Sda(1u); Scl(1u);
    HAL_Delay(50u);
    for(i=0u;i<sizeof(init);i++) if(!Command(init[i])) { oled_ready=0u; return 0u; }
    for(i=0u;i<8u;i++) Line((uint8_t)i,"");
    oled_ready=1u;
    next_refresh_ms=0u;
    return 1u;
}

void Oled_Task(uint32_t now, uint32_t direction, uint32_t duty_permille,
               uint32_t rpm_milli, uint32_t encoder_valid, uint32_t fault_code)
{
    char line[22];
    char number[7];
    if (!oled_ready || (int32_t)(now-next_refresh_ms)<0) return;
    next_refresh_ms=now+250u;
    if (direction==1u) Line(0u,"DIR:FWD");
    else if(direction==2u) Line(0u,"DIR:REV");
    else Line(0u,"DIR:STOP");
    line[0]='P'; line[1]='W'; line[2]='M'; line[3]=':';
    U32(number,duty_permille/10u,3u);
    line[4]=number[0]; line[5]=number[1]; line[6]=number[2]; line[7]='%'; line[8]='\0';
    Line(2u,line);
    line[0]='R'; line[1]='P'; line[2]='M'; line[3]=':';
    U32(number,rpm_milli/1000u,4u);
    line[4]=number[0]; line[5]=number[1]; line[6]=number[2]; line[7]=number[3]; line[8]='.';
    line[9]=(char)('0'+(rpm_milli/100u)%10u); line[10]='\0';
    Line(4u,line);
    if (fault_code) Line(6u,"ENC:ERR");
    else if (encoder_valid) Line(6u,"ENC:OK");
    else Line(6u,"ENC:NO SIG");
}

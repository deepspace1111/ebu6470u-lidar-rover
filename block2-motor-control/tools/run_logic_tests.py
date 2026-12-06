from pathlib import Path
import sys, json, struct, hashlib
ROOT=Path(__file__).resolve().parent.parent
from unicorn import Uc,UC_ARCH_ARM,UC_MODE_THUMB,UC_MODE_MCLASS,UC_HOOK_CODE,UC_HOOK_MEM_READ,UC_HOOK_MEM_WRITE
from unicorn.arm_const import UC_ARM_REG_SP,UC_ARM_REG_LR,UC_ARM_REG_XPSR,UC_ARM_REG_PC
from elftools.elf.elffile import ELFFile

DEST=ROOT

def load(path,system_register_memory=False):
    with path.open('rb') as f:
        elf=ELFFile(f)
        symbols={s.name:int(s['st_value']) for sec in elf.iter_sections() if sec['sh_type']=='SHT_SYMTAB' for s in sec.iter_symbols() if s.name}
        segments=[(int(s['p_vaddr']),s.data()) for s in elf.iter_segments() if s['p_type']=='PT_LOAD' and s['p_filesz']]
    uc=Uc(UC_ARCH_ARM,UC_MODE_THUMB|UC_MODE_MCLASS)
    uc.mem_map(0x08000000,0x80000);uc.mem_map(0x20000000,0x20000)
    if system_register_memory:
        uc.mem_map(0x40000000,0x40000)
        uc.mem_map(0xE0000000,0x100000)
    for address,data in segments:uc.mem_write(address,data)
    sp,pc=struct.unpack('<II',uc.mem_read(0x08000000,8))
    assert 0x20000000<sp<=0x20020000 and sp%8==0,(hex(sp),hex(pc))
    assert pc&1 and 0x08000000<=pc<0x08080000
    uc.reg_write(UC_ARM_REG_SP,sp);uc.reg_write(UC_ARM_REG_LR,0xffffffff)
    uc.reg_write(UC_ARM_REG_XPSR,0x01000000)
    return uc,symbols,pc

test_axf=DEST/'Build'/'LogicTests'/'LogicTests.axf'
uc,symbols,pc=load(test_axf)
def value(name):return struct.unpack('<I',uc.mem_read(symbols[name],4))[0]
def stop(machine,address,size,data):
    if value('test_done')==1:machine.emu_stop()
uc.hook_add(UC_HOOK_CODE,stop)
uc.emu_start(pc|1,0,count=2000000)
result={'test_done':value('test_done'),'test_count':value('test_count'),'test_failures':value('test_failures')}
if result['test_failures']:
    count=min(result['test_failures'],24)
    data=uc.mem_read(symbols['failure_log'],count*12)
    result['failure_log']=[dict(zip(['id','actual','expected'],struct.unpack_from('<III',data,i*12))) for i in range(count)]
print(json.dumps(result,indent=2))
assert result['test_done']==1 and result['test_count']>=50 and result['test_failures']==0,result

hardware=DEST/'Build'/'Hardware'/'Block2_F446RE.axf'
hw,syms,entry=load(hardware,True)
vector_checks={}
for name,index in [('SysTick_Handler',15),('EXTI1_IRQHandler',16+7),('ADC_IRQHandler',16+18),('TIM3_IRQHandler',16+29),('EXTI15_10_IRQHandler',16+40)]:
    actual=struct.unpack('<I',hw.mem_read(0x08000000+index*4,4))[0]
    assert actual==(syms[name]|1),(name,hex(actual),hex(syms[name]))
    vector_checks[name]=hex(actual)
assert 'test_done' not in syms and 'test_main' not in syms
assert 'SystemCoreClock' in syms
reached=[]
def stop_at_main(machine,address,size,data):
    if address==(syms['main']&~1):reached.append(address);machine.emu_stop()
hw.hook_add(UC_HOOK_CODE,stop_at_main)
hw.emu_start(entry|1,0,count=1000000)
assert reached,'Hardware image did not reach main from reset'
result['hardware_image_startup_to_main']='PASS with RCC/SCB register space represented only by memory; no peripherals validated'
result['hardware_vector_table']=vector_checks

# Execute the real initialization code against register memory. This checks writes,
# not oscillator accuracy, timer counting, GPIO voltage or physical pulse capture.
def read32(address):return struct.unpack('<I',hw.mem_read(address,4))[0]
def write32(address,value):hw.mem_write(address,struct.pack('<I',value))
return_address=0x0807fff0
def stop_after_call(machine,address,size,data):
    if address==return_address:machine.emu_stop()
hw.hook_add(UC_HOOK_CODE,stop_after_call)
def invoke(name):
    hw.reg_write(UC_ARM_REG_LR,return_address|1)
    hw.emu_start(syms[name]|1,0,count=1000000)
    assert hw.reg_read(UC_ARM_REG_PC)==return_address,name+' did not return'

setup_checks={}
def setup_check(name,actual,expected):
    assert actual==expected,(name,hex(actual),hex(expected))
    setup_checks[name]=actual

# Supply the configured clock tree; readiness and timing are not emulated.
write32(syms['SystemCoreClock'],84000000)
write32(0x40023808,0x0000100a) # PLL selected, AHB /1, APB1 /2, APB2 /1
invoke('Board_EarlySafe')
setup_check('debug_sleep',read32(0xe0042004)&1,1)
setup_check('motor_inputs_initially_low',read32(0x40020414)&0xc0,0)
invoke('Encoder_Init')
setup_check('pa7_mode',read32(0x40020000)>>14&3,2)
setup_check('pa7_af',read32(0x40020020)>>28&15,2)
setup_check('pa7_pull',read32(0x4002000c)>>14&3,0)
setup_check('tim3_prescaler',read32(0x40000428),83)
setup_check('tim3_period',read32(0x4000042c),65535)
setup_check('tim3_capture_config',read32(0x40000418),0xf1f2)
setup_check('tim3_edges_and_channels',read32(0x40000420),0x13)
setup_check('tim3_interrupts',read32(0x4000040c),7)
setup_check('tim3_internal_clock',read32(0x40000408)&0x4007,0)
setup_check('tim3_enabled',read32(0x40000400)&1,1)
setup_check('tim3_nvic_enable',read32(0xe000e100)&(1<<29),1<<29)
invoke('Pwm_Init')
setup_check('pb6_mode',read32(0x40020400)>>12&3,2)
setup_check('pb6_af',read32(0x40020420)>>24&15,2)
setup_check('tim4_prescaler',read32(0x40000828),0)
setup_check('tim4_period',read32(0x4000082c),4199)
setup_check('tim4_initial_compare',read32(0x40000834),0)
setup_check('tim4_pwm_mode_and_preload',read32(0x40000818)&0xff,0x68)
setup_check('tim4_enabled',read32(0x40000800)&1,1)
invoke('Adc_Init')
setup_check('pa0_analog_mode',read32(0x40020000)&3,3)
setup_check('adc_clock_div4',read32(0x40012304)&0x30000,0x10000)
setup_check('adc_channel_zero',read32(0x40012034)&31,0)
setup_check('adc_144_cycle_sampling',read32(0x40012010)&7,6)
setup_check('pa7_still_af_after_other_initializers',read32(0x40020000)>>14&3,2)
result['hardware_register_setup_checks']=setup_checks
result['hardware_register_setup_scope']='Real Keil initialization functions in Unicorn with RAM standing in for registers and an assumed 84 MHz clock tree. No peripheral timing or electrical behavior emulated.'

# Seed captured register values, then call the real handler. Model TIM3_SR's
# write-zero-to-clear behavior; this does not emulate NVIC exception delivery.
timer_status=0
def status_read(machine,access,address,size,value,data):
    write32(address,timer_status)
def status_write(machine,access,address,size,value,data):
    global timer_status
    timer_status &= value
hw.hook_add(UC_HOOK_MEM_READ,status_read,begin=0x40000410,end=0x40000413)
hw.hook_add(UC_HOOK_MEM_WRITE,status_write,begin=0x40000410,end=0x40000413)
def capture_event(channel,count,flags=0):
    global timer_status
    write32(0x40000430+channel*4,count)
    timer_status=flags|(1<<channel)
    invoke('TIM3_IRQHandler')
    assert timer_status&0x607==0,hex(timer_status)
def capture_fields():
    return struct.unpack('<6I4B',hw.mem_read(syms['capture_state'],28))
irq_checks={}
def irq_check(name,actual,expected):
    assert actual==expected,(name,actual,expected)
    irq_checks[name]=actual

invoke('Encoder_Init')
capture_event(2,1000)
capture_event(1,6000)
capture_event(2,11000)
fields=capture_fields()
irq_check('normal_edges',fields[0],2)
irq_check('normal_period_us',fields[4],10000)
irq_check('normal_high_us',fields[5],5000)
irq_check('normal_period_valid',fields[8],1)
irq_check('normal_duty_valid',fields[9],1)
capture_event(2,12000,1<<10) # overcapture must discard the incomplete period
irq_check('overcapture_count',read32(syms['overrun_count']),1)
irq_check('overcapture_invalidates_period',capture_fields()[8],0)
capture_event(1,17000)
capture_event(2,22000)
irq_check('recovers_after_overcapture',capture_fields()[4],10000)

invoke('Encoder_Init')
capture_event(2,65000)
capture_event(1,1000,1) # falling edge just after overflow, UIF not yet serviced
capture_event(2,5000)
fields=capture_fields()
irq_check('overflow_after_rise_period_us',fields[4],5536)
irq_check('overflow_after_rise_high_us',fields[5],1536)
irq_check('overflow_base_updated_once',read32(syms['overflow_base']),65536)
invoke('Encoder_Init')
capture_event(2,60000)
capture_event(1,65000,1) # capture before overflow, with UIF already pending at service
capture_event(2,5000)
fields=capture_fields()
irq_check('capture_before_overflow_period_us',fields[4],10536)
irq_check('capture_before_overflow_high_us',fields[5],5000)
result['hardware_capture_irq_checks']=irq_checks
result['hardware_capture_irq_scope']='Seeded CCR/SR values with modeled write-zero-to-clear flags; real Keil TIM3_IRQHandler and HAL callbacks execute as function calls. No GPIO transitions, timer timing, or NVIC exception delivery emulated.'
result['hardware_functional_validation']='NOT PERFORMED BY THIS SCRIPT: no physical board, ADC voltage, PWM waveform, encoder signal, SWV or motor behavior validated'
result['method']='Unicorn executes real Keil-generated Cortex-M machine code from reset vectors. LogicTests uses test_system.c without peripheral initialization.'
result['binaries']={str(p.relative_to(DEST)):hashlib.sha256(p.read_bytes()).hexdigest() for p in [hardware,test_axf]}
(DEST/'Tests'/'test_results.json').write_text(json.dumps(result,indent=2),encoding='utf-8')
print('Hardware vector table and reset-to-main software check: PASS')
print('Hardware initialization register-write checks: PASS ('+str(len(setup_checks))+')')
print('Hardware capture handler checks: PASS ('+str(len(irq_checks))+')')

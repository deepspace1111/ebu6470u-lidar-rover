"""Create a separate Keil target using the existing F446 startup and CMSIS."""
from pathlib import Path, PureWindowsPath
from xml.etree import ElementTree as ET
import copy
import sys

root = Path(__file__).resolve().parent
base = root.parent / "block2-motor-control" / "MDK-ARM" / "Block2_F446RE.uvprojx"
tree = ET.parse(base)
targets = tree.find("Targets")
target = targets[0]
for other in list(targets)[1:]:
    targets.remove(other)
target.find("TargetName").text = "VCP_Smoke_F446RE"
common = target.find("TargetOption/TargetCommonOption")
common.find("Cpu").text = common.find("Cpu").text.replace("84000000", "16000000")
for name, value in {"OutputDirectory": ".\\Build\\", "OutputName": "Block3_VCP",
                    "ListingPath": ".\\Build\\", "RegisterFile": "", "SFDFile": ""}.items():
    common.find(name).text = value

def relative_base(path):
    return str(PureWindowsPath("..") / base.parent.parent.relative_to(root.parent).as_posix() / path)

target.find("TargetOption/Utilities/Flash2").text = r"STLink\ST-LINKIII-KEIL_SWO.dll"

arm = target.find("TargetOption/TargetArmAds")
cc = arm.find("Cads/VariousControls")
cc.find("Define").text = "STM32F446xx"
cc.find("IncludePath").text = ";".join(relative_base(path) for path in
    ("Drivers/CMSIS/Core/Include", "Drivers/CMSIS/Device/Include"))
arm.find("LDads/ScatterFile").text = relative_base("MDK-ARM/memory.sct")
groups = target.find("Groups")
groups.clear()
group = ET.SubElement(groups, "Group")
ET.SubElement(group, "GroupName").text = "Block 3 VCP bring-up"
files = ET.SubElement(group, "Files")
for path, filetype in (
    (relative_base("Core/Src/startup_stm32f446xx.s"), "2"),
    (relative_base("Core/Src/system_stm32f4xx.c"), "1"),
    ("vcp_smoke.c", "1"),
):
    file = ET.SubElement(files, "File")
    ET.SubElement(file, "FileName").text = PureWindowsPath(path).name
    ET.SubElement(file, "FileType").text = filetype
    ET.SubElement(file, "FilePath").text = path
ET.register_namespace("xsi", "http://www.w3.org/2001/XMLSchema-instance")
lidar = copy.deepcopy(target)
lidar.find("TargetName").text = "C1_DMA_F446RE"
lidar.find("TargetOption/TargetCommonOption/OutputName").text = "Block3_C1"
lidar.find("TargetOption/TargetCommonOption/OutputDirectory").text = ".\\Build_C1\\"
lidar.find("TargetOption/TargetCommonOption/ListingPath").text = ".\\Build_C1\\"
lidar.find("TargetOption/TargetArmAds/Cads/VariousControls/Define").text += ",BLOCK3_C1"
lidar_files = lidar.find("Groups/Group/Files")
entry = ET.SubElement(lidar_files, "File")
ET.SubElement(entry, "FileName").text = "lidar_scan.c"
ET.SubElement(entry, "FileType").text = "1"
ET.SubElement(entry, "FilePath").text = "lidar_scan.c"
targets.append(lidar)
integrated = copy.deepcopy(lidar)
integrated.find("TargetName").text = "Block3_Integrated_F446RE"
integrated_common = integrated.find("TargetOption/TargetCommonOption")
integrated_common.find("OutputName").text = "Block3_Integrated"
integrated_common.find("OutputDirectory").text = ".\\Build_Integrated\\"
integrated_common.find("ListingPath").text = ".\\Build_Integrated\\"
integrated.find("TargetOption/TargetArmAds/Cads/VariousControls/Define").text += ",BLOCK3_INTEGRATED"
for name in ("block3_peripherals.c", "imu_heading.c", "telemetry_frame.c"):
    entry = ET.SubElement(integrated.find("Groups/Group/Files"), "File")
    ET.SubElement(entry, "FileName").text = name
    ET.SubElement(entry, "FileType").text = "1"
    ET.SubElement(entry, "FilePath").text = name
targets.append(integrated)
fault_test = "--fault-test" in sys.argv
hal_only = "--hal" in sys.argv or fault_test
project_name = "Block3_FaultTest" if fault_test else "Block3_HAL" if hal_only else "Block3_STLink"
if hal_only:
    for other in list(targets):
        if other is not integrated:
            targets.remove(other)
    integrated.find("TargetName").text = f"{project_name}_F446RE"
    integrated_common.find("OutputName").text = project_name
    build_dir = "Build_FaultTest" if fault_test else "Build_HAL"
    integrated_common.find("OutputDirectory").text = f".\\{build_dir}\\"
    integrated_common.find("ListingPath").text = f".\\{build_dir}\\"
    hal_cc = integrated.find("TargetOption/TargetArmAds/Cads/VariousControls")
    hal_cc.find("Define").text += ",BLOCK3_HAL,USE_HAL_DRIVER"
    if fault_test:
        hal_cc.find("Define").text += ",BLOCK3_FAULT_TEST"
    hal_cc.find("IncludePath").text += ";Drivers/hal_config;" + relative_base("Drivers/STM32F4xx_HAL_Driver/Inc")
    hal_group = ET.SubElement(integrated.find("Groups"), "Group")
    ET.SubElement(hal_group, "GroupName").text = "ST HAL v1.7.13"
    hal_files = ET.SubElement(hal_group, "Files")
    for suffix in ("", "_cortex", "_gpio", "_rcc", "_rcc_ex", "_dma", "_tim",
                   "_tim_ex", "_uart", "_i2c", "_i2c_ex"):
        name = f"stm32f4xx_hal{suffix}.c"
        driver_path = f"Drivers/STM32F4xx_HAL_Driver/Src/{name}"
        path = driver_path if (root / driver_path).is_file() else relative_base(driver_path)
        entry = ET.SubElement(hal_files, "File")
        ET.SubElement(entry, "FileName").text = name
        ET.SubElement(entry, "FileType").text = "1"
        ET.SubElement(entry, "FilePath").text = path
ET.indent(tree)
tree.write(root / f"{project_name}.uvprojx", encoding="utf-8", xml_declaration=True)

options = ET.parse(root / "Block3_VCP.uvoptx")
integrated_options = copy.deepcopy(options.findall("Target")[1])
integrated_options.find("TargetName").text = "Block3_Integrated_F446RE"
options.getroot().insert(2, integrated_options)
if hal_only:
    for other in options.findall("Target"):
        if other is not integrated_options:
            options.getroot().remove(other)
    integrated_options.find("TargetName").text = f"{project_name}_F446RE"
source_options = ET.parse(base.with_suffix(".uvoptx"))
source_option = source_options.find("Target/TargetOption")
stlink = next(e for e in source_option.findall("TargetDriverDllRegistry/SetRegEntry")
              if e.findtext("Key") == "ST-LINKIII-KEIL_SWO")
for option in options.findall("Target/TargetOption"):
    option.find("DebugOpt/pMon").text = r"STLink\ST-LINKIII-KEIL_SWO.dll"
    registry = option.find("TargetDriverDllRegistry")
    if registry is None:
        registry = ET.SubElement(option, "TargetDriverDllRegistry")
    for item in list(registry):
        if item.findtext("Key") in ("UL2CM3", "ST-LINKIII-KEIL_SWO"):
            registry.remove(item)
    registry.append(copy.deepcopy(stlink))
ET.indent(options)
options.write(root / f"{project_name}.uvoptx", encoding="utf-8", xml_declaration=True)

################################################################################
# Automatically-generated file. Do not edit!
################################################################################

SHELL = cmd.exe

# Each subdirectory must supply rules for building sources it contributes
Hardware/Platform/device/%.obj: ../Hardware/Platform/device/%.c $(GEN_OPTS) | $(GEN_FILES) $(GEN_MISC_FILES)
	@echo 'C2000 Compiler: "$<"'
	"C:/ti/ti-cgt-c2000_22.6.0.LTS/bin/cl2000" -v28 -ml -mt --float_support=fpu32 --idiv_support=idiv0 --tmu_support=tmu0 -Ooff --include_path="C:/Users/ahmad/workspace_ccstheia/NDT_AUXILIARY_L02_Pulse_Echo_single_element_1511" --include_path="C:/Users/ahmad/workspace_ccstheia/NDT_AUXILIARY_L02_Pulse_Echo_single_element_1511/device" --include_path="C:/ti/C2000Ware_26_01_00_00/driverlib/f28002x/driverlib/" --include_path="C:/Users/ahmad/workspace_ccstheia/NDT_AUXILIARY_L02_Pulse_Echo_single_element_1511/Hardware/Platform/device" --include_path="C:/ti/ti-cgt-c2000_22.6.0.LTS/include" --define=DEBUG --define=RAM --define=_FLASH --c99 --diag_suppress=10063 --diag_warning=225 --diag_wrap=off --display_error_number --gen_func_subsections=on --abi=eabi --preproc_with_compile --preproc_dependency="Hardware/Platform/device/$(basename $(<F)).d_raw" --include_path="C:/Users/ahmad/workspace_ccstheia/NDT_AUXILIARY_L02_Pulse_Echo_single_element_1511/CPU1_RAM/syscfg" --obj_directory="Hardware/Platform/device" $(GEN_OPTS__FLAG) "$<"
	@echo ' '

Hardware/Platform/device/%.obj: ../Hardware/Platform/device/%.asm $(GEN_OPTS) | $(GEN_FILES) $(GEN_MISC_FILES)
	@echo 'C2000 Compiler: "$<"'
	"C:/ti/ti-cgt-c2000_22.6.0.LTS/bin/cl2000" -v28 -ml -mt --float_support=fpu32 --idiv_support=idiv0 --tmu_support=tmu0 -Ooff --include_path="C:/Users/ahmad/workspace_ccstheia/NDT_AUXILIARY_L02_Pulse_Echo_single_element_1511" --include_path="C:/Users/ahmad/workspace_ccstheia/NDT_AUXILIARY_L02_Pulse_Echo_single_element_1511/device" --include_path="C:/ti/C2000Ware_26_01_00_00/driverlib/f28002x/driverlib/" --include_path="C:/Users/ahmad/workspace_ccstheia/NDT_AUXILIARY_L02_Pulse_Echo_single_element_1511/Hardware/Platform/device" --include_path="C:/ti/ti-cgt-c2000_22.6.0.LTS/include" --define=DEBUG --define=RAM --define=_FLASH --c99 --diag_suppress=10063 --diag_warning=225 --diag_wrap=off --display_error_number --gen_func_subsections=on --abi=eabi --preproc_with_compile --preproc_dependency="Hardware/Platform/device/$(basename $(<F)).d_raw" --include_path="C:/Users/ahmad/workspace_ccstheia/NDT_AUXILIARY_L02_Pulse_Echo_single_element_1511/CPU1_RAM/syscfg" --obj_directory="Hardware/Platform/device" $(GEN_OPTS__FLAG) "$<"
	@echo ' '



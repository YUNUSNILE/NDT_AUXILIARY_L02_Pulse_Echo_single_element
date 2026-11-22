################################################################################
# Automatically-generated file. Do not edit!
################################################################################

SHELL = cmd.exe

# Each subdirectory must supply rules for building sources it contributes
build-1994579593: ../Hardware/Platform/ndt_board.syscfg
	@echo 'SysConfig: "$<"'
	"C:/ti/ccs2100/ccs/utils/sysconfig_1.28.0/sysconfig_cli.bat" -s "C:/ti/C2000Ware_26_01_00_00/.metadata/sdk.json" -d "F28002x" -p "80QFP" -r "F28002x_80QFP" --script "C:/Users/ahmad/workspace_ccstheia/NDT_AUXILIARY_L02_Pulse_Echo_single_element_1511/Hardware/Platform/ndt_board.syscfg" -o "syscfg" --compiler ccs
	@echo ' '

syscfg/board.c: build-1994579593 ../Hardware/Platform/ndt_board.syscfg
syscfg/board.h: build-1994579593
syscfg/board.cmd.genlibs: build-1994579593
syscfg/board.opt: build-1994579593
syscfg/board.json: build-1994579593
syscfg/pinmux.csv: build-1994579593
syscfg/adc.dot: build-1994579593
syscfg/c2000ware_libraries.cmd.genlibs: build-1994579593
syscfg/c2000ware_libraries.opt: build-1994579593
syscfg/c2000ware_libraries.c: build-1994579593
syscfg/c2000ware_libraries.h: build-1994579593
syscfg/clocktree.h: build-1994579593
syscfg: build-1994579593

syscfg/%.obj: ./syscfg/%.c $(GEN_OPTS) | $(GEN_FILES) $(GEN_MISC_FILES)
	@echo 'C2000 Compiler: "$<"'
	"C:/ti/ti-cgt-c2000_22.6.0.LTS/bin/cl2000" -v28 -ml -mt --float_support=fpu32 --idiv_support=idiv0 --tmu_support=tmu0 -Ooff --include_path="C:/Users/ahmad/workspace_ccstheia/NDT_AUXILIARY_L02_Pulse_Echo_single_element_1511" --include_path="C:/Users/ahmad/workspace_ccstheia/NDT_AUXILIARY_L02_Pulse_Echo_single_element_1511/device" --include_path="C:/ti/C2000Ware_26_01_00_00/driverlib/f28002x/driverlib/" --include_path="C:/Users/ahmad/workspace_ccstheia/NDT_AUXILIARY_L02_Pulse_Echo_single_element_1511/Hardware/Platform/device" --include_path="C:/ti/ti-cgt-c2000_22.6.0.LTS/include" --define=DEBUG --define=RAM --define=_FLASH --c99 --diag_suppress=10063 --diag_warning=225 --diag_wrap=off --display_error_number --gen_func_subsections=on --abi=eabi --preproc_with_compile --preproc_dependency="syscfg/$(basename $(<F)).d_raw" --include_path="C:/Users/ahmad/workspace_ccstheia/NDT_AUXILIARY_L02_Pulse_Echo_single_element_1511/CPU1_RAM/syscfg" --obj_directory="syscfg" $(GEN_OPTS__FLAG) "$<"
	@echo ' '

Hardware/Platform/%.obj: ../Hardware/Platform/%.c $(GEN_OPTS) | $(GEN_FILES) $(GEN_MISC_FILES)
	@echo 'C2000 Compiler: "$<"'
	"C:/ti/ti-cgt-c2000_22.6.0.LTS/bin/cl2000" -v28 -ml -mt --float_support=fpu32 --idiv_support=idiv0 --tmu_support=tmu0 -Ooff --include_path="C:/Users/ahmad/workspace_ccstheia/NDT_AUXILIARY_L02_Pulse_Echo_single_element_1511" --include_path="C:/Users/ahmad/workspace_ccstheia/NDT_AUXILIARY_L02_Pulse_Echo_single_element_1511/device" --include_path="C:/ti/C2000Ware_26_01_00_00/driverlib/f28002x/driverlib/" --include_path="C:/Users/ahmad/workspace_ccstheia/NDT_AUXILIARY_L02_Pulse_Echo_single_element_1511/Hardware/Platform/device" --include_path="C:/ti/ti-cgt-c2000_22.6.0.LTS/include" --define=DEBUG --define=RAM --define=_FLASH --c99 --diag_suppress=10063 --diag_warning=225 --diag_wrap=off --display_error_number --gen_func_subsections=on --abi=eabi --preproc_with_compile --preproc_dependency="Hardware/Platform/$(basename $(<F)).d_raw" --include_path="C:/Users/ahmad/workspace_ccstheia/NDT_AUXILIARY_L02_Pulse_Echo_single_element_1511/CPU1_RAM/syscfg" --obj_directory="Hardware/Platform" $(GEN_OPTS__FLAG) "$<"
	@echo ' '



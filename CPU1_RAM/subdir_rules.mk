################################################################################
# Automatically-generated file. Do not edit!
################################################################################

SHELL = cmd.exe

# Each subdirectory must supply rules for building sources it contributes
%.obj: ../%.c $(GEN_OPTS) | $(GEN_FILES) $(GEN_MISC_FILES)
	@echo 'C2000 Compiler - building file: "$<"'
	"C:/ti/ti-cgt-c2000_22.6.0.LTS/bin/cl2000" -v28 -ml -mt --float_support=fpu32 --idiv_support=idiv0 --tmu_support=tmu0 -Ooff --include_path="C:/Users/ahmad/workspace_ccstheia/NDT_AUXILIARY_L02_Pulse_Echo_single_element" --include_path="C:/Users/ahmad/workspace_ccstheia/NDT_AUXILIARY_L02_Pulse_Echo_single_element/device" --include_path="C:/ti/C2000Ware_26_01_00_00/driverlib/f28002x/driverlib/" --include_path="C:/ti/ti-cgt-c2000_22.6.0.LTS/include" --define=DEBUG --define=RAM --define=_FLASH --c99 --diag_suppress=10063 --diag_warning=225 --diag_wrap=off --display_error_number --gen_func_subsections=on --abi=eabi --preproc_with_compile --preproc_dependency="$(basename $(<F)).d_raw" --include_path="C:/Users/ahmad/workspace_ccstheia/NDT_AUXILIARY_L02_Pulse_Echo_single_element/CPU1_RAM/syscfg" $(GEN_OPTS__FLAG) "$<"
	@echo 'Finished building: "$<"'
	@echo ' '

build-689692815: ../ndt_board.syscfg
	@echo 'SysConfig - building file: "$<"'
	"C:/ti/ccs2100/ccs/utils/sysconfig_1.28.0/sysconfig_cli.bat" -s "C:/ti/C2000Ware_26_01_00_00/.metadata/sdk.json" -d "F28002x" -p "80QFP" -r "F28002x_80QFP" --script "C:/Users/ahmad/workspace_ccstheia/NDT_AUXILIARY_L02_Pulse_Echo_single_element/ndt_board.syscfg" -o "syscfg" --compiler ccs
	@echo 'Finished building: "$<"'
	@echo ' '

syscfg/board.c: build-689692815 ../ndt_board.syscfg
syscfg/board.h: build-689692815
syscfg/board.cmd.genlibs: build-689692815
syscfg/board.opt: build-689692815
syscfg/board.json: build-689692815
syscfg/pinmux.csv: build-689692815
syscfg/adc.dot: build-689692815
syscfg/c2000ware_libraries.cmd.genlibs: build-689692815
syscfg/c2000ware_libraries.opt: build-689692815
syscfg/c2000ware_libraries.c: build-689692815
syscfg/c2000ware_libraries.h: build-689692815
syscfg/clocktree.h: build-689692815
syscfg: build-689692815

syscfg/%.obj: ./syscfg/%.c $(GEN_OPTS) | $(GEN_FILES) $(GEN_MISC_FILES)
	@echo 'C2000 Compiler - building file: "$<"'
	"C:/ti/ti-cgt-c2000_22.6.0.LTS/bin/cl2000" -v28 -ml -mt --float_support=fpu32 --idiv_support=idiv0 --tmu_support=tmu0 -Ooff --include_path="C:/Users/ahmad/workspace_ccstheia/NDT_AUXILIARY_L02_Pulse_Echo_single_element" --include_path="C:/Users/ahmad/workspace_ccstheia/NDT_AUXILIARY_L02_Pulse_Echo_single_element/device" --include_path="C:/ti/C2000Ware_26_01_00_00/driverlib/f28002x/driverlib/" --include_path="C:/ti/ti-cgt-c2000_22.6.0.LTS/include" --define=DEBUG --define=RAM --define=_FLASH --c99 --diag_suppress=10063 --diag_warning=225 --diag_wrap=off --display_error_number --gen_func_subsections=on --abi=eabi --preproc_with_compile --preproc_dependency="syscfg/$(basename $(<F)).d_raw" --include_path="C:/Users/ahmad/workspace_ccstheia/NDT_AUXILIARY_L02_Pulse_Echo_single_element/CPU1_RAM/syscfg" --obj_directory="syscfg" $(GEN_OPTS__FLAG) "$<"
	@echo 'Finished building: "$<"'
	@echo ' '



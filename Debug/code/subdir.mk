################################################################################
# Automatically-generated file. Do not edit!
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
"../code/PIDLib.c" \
"../code/motor_control.c" \
"../code/zf_image_otsu.c" 

COMPILED_SRCS += \
"code/PIDLib.src" \
"code/motor_control.src" \
"code/zf_image_otsu.src" 

C_DEPS += \
"./code/PIDLib.d" \
"./code/motor_control.d" \
"./code/zf_image_otsu.d" 

OBJS += \
"code/PIDLib.o" \
"code/motor_control.o" \
"code/zf_image_otsu.o" 


# Each subdirectory must supply rules for building sources it contributes
"code/PIDLib.src":"../code/PIDLib.c" "code/subdir.mk"
	cctc -cs --dep-file="$*.d" --misrac-version=2012 -D__CPU__=tc26xb "-fC:/Users/wu/AURIX-v1.10.40-workspace/smartcar_2.0/Debug/TASKING_C_C___Compiler-Include_paths__-I_.opt" --iso=99 --c++14 --language=+volatile --exceptions --anachronisms --fp-model=3 -O0 --tradeoff=4 --compact-max-size=200 -g -Wc-w544 -Wc-w557 -Ctc26xb -Y0 -N0 -Z0 -o "$@" "$<"
"code/PIDLib.o":"code/PIDLib.src" "code/subdir.mk"
	astc -Og -Os --no-warnings= --error-limit=42 -o  "$@" "$<"
"code/motor_control.src":"../code/motor_control.c" "code/subdir.mk"
	cctc -cs --dep-file="$*.d" --misrac-version=2012 -D__CPU__=tc26xb "-fC:/Users/wu/AURIX-v1.10.40-workspace/smartcar_2.0/Debug/TASKING_C_C___Compiler-Include_paths__-I_.opt" --iso=99 --c++14 --language=+volatile --exceptions --anachronisms --fp-model=3 -O0 --tradeoff=4 --compact-max-size=200 -g -Wc-w544 -Wc-w557 -Ctc26xb -Y0 -N0 -Z0 -o "$@" "$<"
"code/motor_control.o":"code/motor_control.src" "code/subdir.mk"
	astc -Og -Os --no-warnings= --error-limit=42 -o  "$@" "$<"
"code/zf_image_otsu.src":"../code/zf_image_otsu.c" "code/subdir.mk"
	cctc -cs --dep-file="$*.d" --misrac-version=2012 -D__CPU__=tc26xb "-fC:/Users/wu/AURIX-v1.10.40-workspace/smartcar_2.0/Debug/TASKING_C_C___Compiler-Include_paths__-I_.opt" --iso=99 --c++14 --language=+volatile --exceptions --anachronisms --fp-model=3 -O0 --tradeoff=4 --compact-max-size=200 -g -Wc-w544 -Wc-w557 -Ctc26xb -Y0 -N0 -Z0 -o "$@" "$<"
"code/zf_image_otsu.o":"code/zf_image_otsu.src" "code/subdir.mk"
	astc -Og -Os --no-warnings= --error-limit=42 -o  "$@" "$<"

clean: clean-code

clean-code:
	-$(RM) ./code/PIDLib.d ./code/PIDLib.o ./code/PIDLib.src ./code/motor_control.d ./code/motor_control.o ./code/motor_control.src ./code/zf_image_otsu.d ./code/zf_image_otsu.o ./code/zf_image_otsu.src

.PHONY: clean-code


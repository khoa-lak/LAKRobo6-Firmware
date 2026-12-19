Import("env")
import os
import shutil

OUTPUT_PREFIXES = {
    "genericSTM32F103VE": "LAKRobo6_STM32F103VET6",
    "genericSTM32F407VET6": "LAKRobo6_STM32F407VET6",
    "genericSTM32F407VGT6": "LAKRobo6_STM32F407VGT6",
    "test_usb": "TEST_USB_F103VET6",
    "test_usb_f407ve": "TEST_USB_F407VET6",
}

def generate_bin_and_hex(source, target, env):
    elf_path = str(target[0])
    build_dir = os.path.dirname(elf_path)
    bin_path = os.path.join(build_dir, "firmware.bin")
    hex_path = os.path.join(build_dir, "firmware.hex")

    objcopy = env.subst("$OBJCOPY")
    env.Execute(f'"{objcopy}" -O binary "{elf_path}" "{bin_path}"')
    env.Execute(f'"{objcopy}" -O ihex "{elf_path}" "{hex_path}"')

    out_dir = os.path.join(env.subst("$PROJECT_DIR"), "build_output")
    os.makedirs(out_dir, exist_ok=True)
    pio_env = env.subst("$PIOENV")
    prefix = OUTPUT_PREFIXES.get(pio_env, f"LAKRobo6_{pio_env}")
    shutil.copy2(bin_path, os.path.join(out_dir, f"{prefix}.bin"))
    shutil.copy2(hex_path, os.path.join(out_dir, f"{prefix}.hex"))
    print(f"[BUILD_OUTPUT] Exported {prefix}.bin and {prefix}.hex to: {out_dir}")

env.AddPostAction("$BUILD_DIR/${PROGNAME}.elf", generate_bin_and_hex)

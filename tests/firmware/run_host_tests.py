"""Run portable C++ logic checks using g++ and a small Arduino API shim.
Does not build an ESP32 binary or validate physical signals/timing.
"""
from pathlib import Path
import shutil, subprocess, tempfile
here=Path(__file__).resolve().parent
source=here.parents[1]/'arduino'/'base_esp32'
with tempfile.TemporaryDirectory() as d:
    build=Path(d)
    for file in source.iterdir():
        if file.is_file(): shutil.copy(file,build/file.name)
    for file in ['Arduino.h','test_motion.cpp','test_sensor.cpp']: shutil.copy(here/file,build/file)
    # Parse the whole .ino as C++ with the host API shim; actual Arduino toolchain still required.
    subprocess.run(['g++','-std=c++11','-Wall','-Wextra','-Werror','-I',d,'-x','c++','-fsyntax-only',str(build/'base_esp32.ino'),str(build/'motor_control.cpp'),str(build/'sensors.cpp')],check=True)
    subprocess.run(['g++','-std=c++11','-Wall','-Wextra','-Werror','-I',d,str(build/'test_sensor.cpp'),str(build/'sensors.cpp'),'-o',str(build/'sensor_test')],check=True)
    subprocess.run([str(build/'sensor_test')],check=True)
    print('FS7 calibration host test passed')
    base=(build/'config.h').read_text()
    def setflag(text,name,value):
        import re
        new,n=re.subn(r'(%s\s*=\s*)(true|false)'%name,r'\g<1>'+('true' if value else 'false'),text)
        assert n==1,name
        return new
    # Locked; unlocked with the shipped heartbeat setting; unlocked with the watchdog active.
    for enable,heartbeat in ((False,False),(True,False),(True,True)):
        text=setflag(setflag(base,'MOTION_ENABLED',enable),'HEARTBEAT_ENABLED',heartbeat)
        (build/'config.h').write_text(text)
        print('--- MOTION_ENABLED=%s HEARTBEAT_ENABLED=%s'%(enable,heartbeat))
        exe=build/'motion_test'
        subprocess.run(['g++','-std=c++11','-O2','-Wall','-Wextra','-Werror','-I',d,str(build/'test_motion.cpp'),str(build/'motor_control.cpp'),'-o',str(exe)],check=True)
        subprocess.run([str(exe)],check=True)

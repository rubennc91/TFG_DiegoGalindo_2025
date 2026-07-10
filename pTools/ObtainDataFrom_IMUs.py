import serial
import os
from pathlib import Path

PORT = "COM7"
BAUD = 921600

desktop_path = Path.home()/ "Desktop\TFG_MatLab"
output_file = desktop_path / "datos_nav.txt"

print ("Guardando datos en: ", output_file )

ser = serial.Serial(PORT, BAUD, timeout=1)

with open (output_file, "w") as f:
    print ("Leyendo datos... (Ctrl + c para detener)")
    
    try:
        while True:
            line = ser.readline().decode(errors="ignore").strip()
            if line:
                print(line)
                f.write(line + "\n")
                f.flush()
    except KeyboardInterrupt:
        print("\n Captura detenida por el usuario.")
ser.close()
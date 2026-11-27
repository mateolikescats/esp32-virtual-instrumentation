import serial
import time

# Se define el puerto al que esta conectado el microcontrolador
PUERTO = '/dev/ttyUSB0'  # en Windows es 'COM3'

# Se define la velocidad, la cual debe coincidir con el microcontrolador.
Baudrate = 115200

try:
    # Se inicializa la conexion serial. 
    # Se establece un timeout de 1 segundo para evitar bloqueos en la lectura.
    conexion_serial = serial.Serial(PUERTO, Baudrate, timeout=1)
  
      
       
    
    # --- PROCEDIMIENTO DE RECEPCION ---
    
    time.sleep(0.1)
    
    # Se verifica si hay bytes esperando en el bufer de entrada de la computadora.
    if conexion_serial.in_waiting > 0:
        
        # Se lee la linea de respuesta proveniente del microcontrolador.
        respuesta_bytes = conexion_serial.readline()
        
        # Se convierte la respuesta de bytes a texto
        Valor = respuesta_bytes.decode('utf-8').strip()


except serial.SerialException as error:
    # Se captura y muestra cualquier error relacionado con la apertura del puerto.
    print(f"Error al abrir el puerto serial: {error}")

finally:
    # Se asegura que el puerto se cierre correctamente al finalizar o si ocurre un error.
    if 'conexion_serial' in locals() and conexion_serial.is_open:
        conexion_serial.close()
        print("Puerto serial cerrado.")

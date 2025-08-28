import rclpy
from rclpy.node import Node
import Jetson.GPIO as GPIO # Para controlar los GPIOs de la Jetson Nano
import time # Usado para una pausa inicial breve si es necesario

# --- CONFIGURACIÓN DE PINES GPIO ---
# ¡IMPORTANTE! Define los pines físicos (BOARD mode) que conectarás a tu FPGA.
# Confirma estos números con el pinout de tu Jetson Nano.
# Cuando el número 3 (0011 binario) sea establecido:
# - GPIO_PINS[0] (Pin 33 aquí) se pondrá en HIGH (corresponde a Bit 0)
# - GPIO_PINS[1] (Pin 31 aquí) se pondrá en HIGH (corresponde a Bit 1)
# - GPIO_PINS[2] (Pin 29 aquí) se pondrá en LOW (corresponde a Bit 2)
# - GPIO_PINS[3] (Pin 23 aquí) se pondrá en LOW (corresponde a Bit 3)
GPIO_PINS = [
    33,  # Pin físico 33
    31,  # Pin físico 31
    29,  # Pin físico 29
    23   # Pin físico 23
]
# --- FIN CONFIGURACIÓN DE PINES GPIO ---

class GpioDirectTestNode(Node):
    def __init__(self):
        super().__init__('gpio_direct_test_node')

        self.get_logger().info('Nodo "gpio_direct_test_node" iniciado.')
        self.get_logger().info(f'Configurando pines GPIO (modo BOARD): {GPIO_PINS}')

        # 1. Configuración inicial de los pines GPIO
        GPIO.setmode(GPIO.BOARD) # Usamos la numeración física de la cabecera de 40 pines
        for pin in GPIO_PINS:
            # Configurar como salida y apagados inicialmente para un estado conocido
            GPIO.setup(pin, GPIO.OUT, initial=GPIO.LOW)
            time.sleep(0.01) # Pequeña pausa para asegurar la configuración individual

        # 2. Establecer el estado de los GPIOs para representar el número 3 (0011 binario)
        value_to_send = 3
        self.set_gpios_from_number(value_to_send)

        self.get_logger().info('\nGPIOs establecidos al patrón binario de 3 (0011).')
        self.get_logger().info('Este estado se mantendrá. Presiona Ctrl+C para detener el nodo y limpiar los GPIOs.')

    def set_gpios_from_number(self, value):
        """
        Establece el estado de los GPIOs basándose en el valor entero.
        Solo se consideran los 4 bits menos significativos.
        """
        self.get_logger().info(f'Estableciendo pines para el valor: {value} (binario: {value:04b})')

        # Tomar solo los 4 bits menos significativos del valor
        control_pattern = value & 0xF

        # Recorrer cada pin en nuestra lista y establecer su estado
        for i, pin in enumerate(GPIO_PINS):
            # Verificar el i-ésimo bit del patrón de control
            if (control_pattern >> i) & 1:
                GPIO.output(pin, GPIO.HIGH)
                self.get_logger().info(f'  --> Pin {pin} (corresponde a Bit {i}) establecido a HIGH')
            else:
                GPIO.output(pin, GPIO.LOW)
                self.get_logger().info(f'  --> Pin {pin} (corresponde a Bit {i}) establecido a LOW')

    def destroy_node(self):
        # ¡MUY IMPORTANTE! Limpiar los pines GPIO al cerrar el nodo para liberar recursos.
        self.get_logger().info('Limpiando GPIOs de la Jetson Nano antes de apagar...')
        GPIO.cleanup()
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    gpio_direct_test_node = GpioDirectTestNode()
    try:
        rclpy.spin(gpio_direct_test_node) # Mantener el nodo corriendo indefinidamente
    except KeyboardInterrupt:
        pass # Permite una salida limpia con Ctrl+C
    finally:
        gpio_direct_test_node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
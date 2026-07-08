import serial

class serial_test:
    def __init__(self):
        
        try:
            self.serial_conn = serial.Serial(
                port='/dev/ttyUSB0',
                baudrate=115200,
                timeout=1.0
            )

        except serial.SerialException as e:
            print(f'Failed to open serial port: {e}')
            self.serial_conn = None

    def _send_command(self, command_bytes):
        """Send command via serial port."""
        if self.serial_conn is None or not self.serial_conn.is_open:
            print('Serial port not open')
            return False
        
        try:
            self.serial_conn.write(command_bytes)
            return True
        except serial.SerialException as e:
            print(f'Serial write failed: {e}')
            return False

ret = serial_test()
ret._send_command(b'hello world')
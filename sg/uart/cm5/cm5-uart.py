#!/usr/bin/env python3

import serial
import time
import threading
from datetime import datetime

class RPiESP32Communication:
    def __init__(self, serial_port='/dev/ttyAMA0', baudrate=115200):
        self.serial_port = serial_port
        self.baudrate = baudrate
        self.ser = None
        self.running = False
        self.receive_callback = None
        
    def initialize_serial(self):
        try:
            self.ser = serial.Serial(
                port=self.serial_port,
                baudrate=self.baudrate,
                parity=serial.PARITY_NONE,
                stopbits=serial.STOPBITS_ONE,
                bytesize=serial.EIGHTBITS,
                timeout=1  
            )
            
            self.ser.reset_input_buffer()
            self.ser.reset_output_buffer()
            
            print(f"serial init OK: {self.serial_port}, baud: {self.baudrate}")
            return True
            
        except serial.SerialException as e:
            print(f"serial init failed: {e}")
            return False
    
    def set_receive_callback(self, callback):
        self.receive_callback = callback
    
    def start_communication(self):
        if not self.initialize_serial():
            return False
        
        self.running = True
        
        # 启动接收线程
        receive_thread = threading.Thread(target=self._receive_loop)
        receive_thread.daemon = True
        receive_thread.start()
        
        return True
    
    def stop_communication(self):
        self.running = False
        if self.ser and self.ser.is_open:
            self.ser.close()
        print("stop")
    
    def send_message(self, message):
        """send message to ESP32"""
        if self.ser and self.ser.is_open:
            try:
                # 确保消息以换行符结束
                if not message.endswith('\n'):
                    message += '\n'
                
                self.ser.write(message.encode('utf-8'))
                self.ser.flush() 
                print(f"send:{message.strip()}")
                
            except serial.SerialException as e:
                print(f"send fail: {e}")
        else:
            print("uart do not connect")
    
    def _receive_loop(self):
        buffer = ""
        
        while self.running:
            if self.ser and self.ser.in_waiting > 0:
                try:
                    # 读取数据
                    data = self.ser.read(self.ser.in_waiting).decode('utf-8', errors='ignore')
                    buffer += data
                    
                    # 处理完整消息（以换行符分隔）
                    while '\n' in buffer:
                        line, buffer = buffer.split('\n', 1)
                        line = line.strip()
                        
                        if line:  # 忽略空行
                            timestamp = datetime.now().strftime("%H:%M:%S")
                            print(f"[{timestamp} rev] {line}")
                            
                            if self.receive_callback:
                                self.receive_callback(line)
                            
                except serial.SerialException as e:
                    print(f"data error: {e}")
                    time.sleep(0.1)
            
            time.sleep(0.01)  # 短暂休眠减少CPU占用

def main():
    message="cm5-seengreat"
    comm = RPiESP32Communication()
    
    if not comm.start_communication():
        return
    
    try:
        while comm.running:
            comm.send_message(message)
            
            time.sleep(5)
            
    except KeyboardInterrupt:
        print("\n get interrupt ，out...")
    finally:
        comm.stop_communication()

if __name__ == "__main__":
    # 提示信息
    print("=" * 50)
    print("Pi5 - ESP32 serial communication")
    print("ensure: sudo raspi-config -> Interface Options -> Serial Port")
    print("=" * 50)
    
    import os
    if os.geteuid() != 0:
        print("note: not root，if a permission error occurs,please run with sudo")
    
    main()
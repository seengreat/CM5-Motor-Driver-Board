void setup() {
    Serial.begin(115200);
    Serial.println("ESP32 UART RECV START......");
    Serial.println("Wait for data receive...");
}

String receivedString = "esp32";

void loop() {
    // 检查是否有数据可读
    if (Serial.available() > 0) {
        // 读取接收到的数据
        char receivedChar = Serial.read();//get byte one by one 

        if (receivedChar == '\n')//If the terminator in the string is received
        { 
            Serial.print("ESP32 recv: ");
            Serial.println(receivedString);
            receivedString = "esp32 "; // 清空字符串，准备接收下一段
        } 
        else //The terminator in the string has not been reached yet.
        {
            receivedString += receivedChar;
        }
    }
    // 短暂延迟，避免过于频繁的检查
    delay(10);
}
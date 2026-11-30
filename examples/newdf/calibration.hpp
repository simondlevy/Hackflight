   static void calculate_IMU_error() {

   int16_t AcX,AcY,AcZ,GyX,GyY,GyZ;
   AccErrorX = 0.0;
   AccErrorY = 0.0;
   AccErrorZ = 0.0;
   GyroErrorX = 0.0;
   GyroErrorY= 0.0;
   GyroErrorZ = 0.0;

   int c = 0;
   while (c < 12000) {
   mpu6050.getMotion6(&AcX, &AcY, &AcZ, &GyX, &GyY, &GyZ);

        AccX  = AcX / ACCEL_SCALE_FACTOR;
        AccY  = AcY / ACCEL_SCALE_FACTOR;
        AccZ  = AcZ / ACCEL_SCALE_FACTOR;
        GyroX = GyX / GYRO_SCALE_FACTOR;
        GyroY = GyY / GYRO_SCALE_FACTOR;
        GyroZ = GyZ / GYRO_SCALE_FACTOR;

        AccErrorX  = AccErrorX + AccX;
        AccErrorY  = AccErrorY + AccY;
        AccErrorZ  = AccErrorZ + AccZ;
        GyroErrorX = GyroErrorX + GyroX;
        GyroErrorY = GyroErrorY + GyroY;
        GyroErrorZ = GyroErrorZ + GyroZ;
        c++;
    }

    AccErrorX  = AccErrorX / c;
    AccErrorY  = AccErrorY / c;
    AccErrorZ  = AccErrorZ / c - 1.0;
    GyroErrorX = GyroErrorX / c;
    GyroErrorY = GyroErrorY / c;
    GyroErrorZ = GyroErrorZ / c;

    Serial.print("float AccErrorX = ");
    Serial.print(AccErrorX);
    Serial.println(";");
    Serial.print("float AccErrorY = ");
    Serial.print(AccErrorY);
    Serial.println(";");
    Serial.print("float AccErrorZ = ");
    Serial.print(AccErrorZ);
    Serial.println(";");

    Serial.print("float GyroErrorX = ");
    Serial.print(GyroErrorX);
    Serial.println(";");
    Serial.print("float GyroErrorY = ");
    Serial.print(GyroErrorY);
    Serial.println(";");
    Serial.print("float GyroErrorZ = ");
    Serial.print(GyroErrorZ);
    Serial.println(";");

    Serial.println("Paste these values in user specified variables section and " 
            "comment out calculate_IMU_error() in static void setup.");
}

static void calibrateAttitude() {

    for (int i = 0; i <= 10000; i++) {
        prev_time = current_time;      
        current_time = micros();      
        dt = (current_time - prev_time)/1000000.0; 
        GetImuData();
        EstimateState(GyroX, -GyroY, -GyroZ, -AccX, AccY, AccZ, dt);
        RunLoopDelay(2000); 
    }
}

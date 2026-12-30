#include <ModbusMaster.h>

// --- Hardware Pin Configuration ---
#define MAX485_DE_RE 4
#define RX_PIN       16
#define TX_PIN       17

// --- S-pH-01 Modbus Settings (User Guide v2.1) ---
#define BAUD_RATE          9600
#define TEMP_REGISTER      0x0000  // Temperature (INT16, divide by 100)
#define PH_REGISTER        0x0001  // pH value (UINT16, divide by 100)
#define TEMP_COMP_REGISTER 0x0020  // 0: External, 1: Disabled (default), 2: On-board

// Calibration Registers (write 0xFFFF to calibrate at that buffer point)
#define CAL_PH_401    0x0030  // pH = 4.01
#define CAL_PH_700    0x0031  // pH = 7.00
#define CAL_PH_1001   0x0032  // pH = 10.01

// Communication Settings
#define ADDR_REGISTER 0x0200  // SLAVEADDRESS (takes effect after power-cycle)

ModbusMaster node;

void preTransmission() {
  digitalWrite(MAX485_DE_RE, HIGH);
}

void postTransmission() {
  Serial2.flush();
  delayMicroseconds(500);
  digitalWrite(MAX485_DE_RE, LOW);
}

void printMenu() {
  Serial.println("\n=== S-pH-01 Modbus Utility ===");
  Serial.println("1. Scan Modbus Addresses (1 - 247)");
  Serial.println("2. Change Device Address");
  Serial.println("3. pH Calibration (4.01 / 7.00 / 10.01)");
  Serial.println("4. Read pH & Temperature (by Slave ID)");
  Serial.println("5. Enable / Disable On-Board Temperature Sensor");
  Serial.println("6. Read Temperature Only (by Slave ID)");
  Serial.println("Enter 1, 2, 3, 4, 5, or 6:");
}

int readIntFromSerial(const char* prompt) {
  Serial.print(prompt);
  while (!Serial.available()) {
    delay(10);
  }
  int val = Serial.parseInt();
  while (Serial.available()) Serial.read(); // Clear trailing newline
  Serial.println(val);
  return val;
}

const char* tempModeLabel(uint16_t mode) {
  switch (mode) {
    case 0:  return "0 (External Temperature Sensor)";
    case 1:  return "1 (Disabled)";
    case 2:  return "2 (On-Board Temperature Sensor)";
    default: return "Unknown";
  }
}

void scanAddresses() {
  Serial.println("\nScanning Modbus IDs 1 to 247...");
  int foundCount = 0;

  for (uint8_t id = 1; id <= 247; id++) {
    node.begin(id, Serial2);
    // Read 2 registers starting at 0x0000: [0] = Temperature, [1] = pH
    uint8_t result = node.readHoldingRegisters(TEMP_REGISTER, 2);

    if (result == node.ku8MBSuccess) {
      int16_t rawTemp = (int16_t)node.getResponseBuffer(0);
      uint16_t rawPh  = node.getResponseBuffer(1);

      Serial.print("[FOUND] Slave ID: ");
      Serial.print(id);
      Serial.print(" | Temp: ");
      Serial.print(rawTemp / 100.0, 2);
      Serial.print(" C | pH: ");
      Serial.println(rawPh / 100.0, 2);
      foundCount++;
    }
    delay(25);
  }

  Serial.print("Scan complete. Devices found: ");
  Serial.println(foundCount);
}

void changeAddress() {
  int currentId = readIntFromSerial("\nEnter CURRENT Slave ID (1-247): ");
  int newId     = readIntFromSerial("Enter NEW Slave ID (1-247): ");

  if (currentId < 1 || currentId > 247 || newId < 1 || newId > 247) {
    Serial.println("ERROR: IDs must be between 1 and 247.");
    return;
  }

  node.begin(currentId, Serial2);
  Serial.print("Writing new ID ");
  Serial.print(newId);
  Serial.print(" to register 0x");
  Serial.print(ADDR_REGISTER, HEX);
  Serial.print(" on device ");
  Serial.print(currentId);
  Serial.println("...");

  // Function Code 0x06 (Write Single Holding Register)
  uint8_t result = node.writeSingleRegister(ADDR_REGISTER, newId);

  if (result == node.ku8MBSuccess) {
    Serial.println("SUCCESS: Write command accepted!");
    Serial.println("ACTION REQUIRED: Power-cycle the sensor (unplug VCC for 3 seconds),");
    Serial.println("then run Option 1 (Scanner) to confirm the new Slave ID.");
  } else {
    Serial.print("ERROR writing new ID | Code: 0x");
    Serial.println(result, HEX);
  }
}

void calibratePh() {
  int targetId = readIntFromSerial("\nEnter Slave ID to calibrate (e.g. 12 or 13): ");
  if (targetId < 1 || targetId > 247) {
    Serial.println("ERROR: ID must be between 1 and 247.");
    return;
  }

  Serial.println("\nSelect Calibration Buffer Point:");
  Serial.println("  1 -> pH 4.01  (Register 0x0030)");
  Serial.println("  2 -> pH 7.00  (Register 0x0031)");
  Serial.println("  3 -> pH 10.01 (Register 0x0032)");
  int point = readIntFromSerial("Enter 1, 2, or 3: ");

  uint16_t calReg = 0;
  const char* label = "";

  if (point == 1) {
    calReg = CAL_PH_401;
    label = "pH 4.01";
  } else if (point == 2) {
    calReg = CAL_PH_700;
    label = "pH 7.00";
  } else if (point == 3) {
    calReg = CAL_PH_1001;
    label = "pH 10.01";
  } else {
    Serial.println("ERROR: Invalid calibration point.");
    return;
  }

  node.begin(targetId, Serial2);

  // Show live readings so user can wait for stability
  Serial.print("\nImmerse electrode in ");
  Serial.print(label);
  Serial.println(" buffer solution.");
  Serial.println("Showing live readings every 1s. Send ANY character (e.g. 'y') to trigger calibration, or 'q' to cancel:");

  while (true) {
    if (Serial.available()) {
      char c = Serial.read();
      while (Serial.available()) Serial.read();
      if (c == 'q' || c == 'Q') {
        Serial.println("Calibration cancelled.");
        return;
      }
      break; // Proceed to write 0xFFFF
    }

    uint8_t r = node.readHoldingRegisters(TEMP_REGISTER, 2);
    if (r == node.ku8MBSuccess) {
      int16_t rawTemp = (int16_t)node.getResponseBuffer(0);
      uint16_t rawPh  = node.getResponseBuffer(1);
      Serial.print("  Live -> Temp: ");
      Serial.print(rawTemp / 100.0, 2);
      Serial.print(" C | pH: ");
      Serial.println(rawPh / 100.0, 2);
    } else {
      Serial.print("  Live read error: 0x");
      Serial.println(r, HEX);
    }
    delay(1000);
  }

  // Write 0xFFFF to trigger calibration on the S-pH-01
  Serial.print("Calibrating ");
  Serial.print(label);
  Serial.print(" (writing 0xFFFF to 0x");
  Serial.print(calReg, HEX);
  Serial.println(")...");

  uint8_t result = node.writeSingleRegister(calReg, 0xFFFF);

  if (result == node.ku8MBSuccess) {
    Serial.print("SUCCESS: ");
    Serial.print(label);
    Serial.println(" calibration saved to sensor memory!");
    delay(500);

    // Read back the calibrated pH value to confirm
    uint8_t check = node.readHoldingRegisters(PH_REGISTER, 1);
    if (check == node.ku8MBSuccess) {
      Serial.print("Post-calibration reading -> pH: ");
      Serial.println(node.getResponseBuffer(0) / 100.0, 2);
    }
  } else {
    Serial.print("ERROR calibrating sensor | Code: 0x");
    Serial.println(result, HEX);
  }
}

void readSensorData() {
  int targetId = readIntFromSerial("\nEnter Slave ID to read (e.g. 12 or 13): ");
  if (targetId < 1 || targetId > 247) {
    Serial.println("ERROR: ID must be between 1 and 247.");
    return;
  }

  node.begin(targetId, Serial2);
  Serial.print("\nReading Slave ID ");
  Serial.print(targetId);
  Serial.println(" every 1s. Send 'q' to return to menu:");

  while (true) {
    if (Serial.available()) {
      char c = Serial.read();
      while (Serial.available()) Serial.read();
      if (c == 'q' || c == 'Q') {
        Serial.println("Stopped reading.");
        return;
      }
    }

    // Read 2 holding registers starting at 0x0000: [0] = Temperature, [1] = pH
    uint8_t result = node.readHoldingRegisters(TEMP_REGISTER, 2);
    if (result == node.ku8MBSuccess) {
      int16_t rawTemp = (int16_t)node.getResponseBuffer(0);
      uint16_t rawPh  = node.getResponseBuffer(1);

      Serial.print("[ID ");
      Serial.print(targetId);
      Serial.print("] Temp: ");
      Serial.print(rawTemp / 100.0, 2);
      Serial.print(" C | pH: ");
      Serial.println(rawPh / 100.0, 2);
    } else {
      Serial.print("[ID ");
      Serial.print(targetId);
      Serial.print("] Read error: 0x");
      Serial.println(result, HEX);
    }
    delay(1000);
  }
}

void setTempSensorMode() {
  int targetId = readIntFromSerial("\nEnter Slave ID (e.g. 12 or 13): ");
  if (targetId < 1 || targetId > 247) {
    Serial.println("ERROR: ID must be between 1 and 247.");
    return;
  }

  node.begin(targetId, Serial2);

  // Read current mode from register 0x0020
  uint8_t r = node.readHoldingRegisters(TEMP_COMP_REGISTER, 1);
  if (r == node.ku8MBSuccess) {
    uint16_t currentMode = node.getResponseBuffer(0);
    Serial.print("Current mode: ");
    Serial.println(tempModeLabel(currentMode));
  } else {
    Serial.print("Warning: Could not read current mode (Error 0x");
    Serial.print(r, HEX);
    Serial.println(")");
  }

  Serial.println("\nSelect Temperature Compensation Mode (Register 0x0020):");
  Serial.println("  1 -> Disable temperature sensor (Default)");
  Serial.println("  2 -> Enable ON-BOARD temperature sensor");
  Serial.println("  0 -> Enable EXTERNAL temperature sensor");
  int mode = readIntFromSerial("Enter 0, 1, or 2: ");

  if (mode < 0 || mode > 2) {
    Serial.println("ERROR: Invalid selection. Enter 0, 1, or 2.");
    return;
  }

  Serial.print("Writing value ");
  Serial.print(mode);
  Serial.print(" to register 0x");
  Serial.print(TEMP_COMP_REGISTER, HEX);
  Serial.println("...");

  uint8_t result = node.writeSingleRegister(TEMP_COMP_REGISTER, (uint16_t)mode);
  if (result == node.ku8MBSuccess) {
    Serial.print("SUCCESS: Temperature sensor mode set to ");
    Serial.println(tempModeLabel((uint16_t)mode));
    Serial.println("(Setting is saved in sensor memory across power cycles.)");

    // Read back to confirm
    delay(200);
    uint8_t check = node.readHoldingRegisters(TEMP_COMP_REGISTER, 1);
    if (check == node.ku8MBSuccess) {
      Serial.print("Confirmed register 0x0020 value: ");
      Serial.println(tempModeLabel(node.getResponseBuffer(0)));
    }
  } else {
    Serial.print("ERROR setting temperature sensor mode | Code: 0x");
    Serial.println(result, HEX);
  }
}

void readTemperatureOnly() {
  int targetId = readIntFromSerial("\nEnter Slave ID to read temperature (e.g. 12 or 13): ");
  if (targetId < 1 || targetId > 247) {
    Serial.println("ERROR: ID must be between 1 and 247.");
    return;
  }

  node.begin(targetId, Serial2);
  Serial.print("\nReading Temperature from Slave ID ");
  Serial.print(targetId);
  Serial.println(" every 1s. Send 'q' to return to menu:");

  while (true) {
    if (Serial.available()) {
      char c = Serial.read();
      while (Serial.available()) Serial.read();
      if (c == 'q' || c == 'Q') {
        Serial.println("Stopped reading temperature.");
        return;
      }
    }

    // Read 1 holding register at 0x0000: Temperature (INT16, divide by 100)
    uint8_t result = node.readHoldingRegisters(TEMP_REGISTER, 1);
    if (result == node.ku8MBSuccess) {
      int16_t rawTemp = (int16_t)node.getResponseBuffer(0);
      Serial.print("[ID ");
      Serial.print(targetId);
      Serial.print("] Temp: ");
      Serial.print(rawTemp / 100.0, 2);
      Serial.println(" C");
    } else {
      Serial.print("[ID ");
      Serial.print(targetId);
      Serial.print("] Read error: 0x");
      Serial.println(result, HEX);
    }
    delay(1000);
  }
}

void setup() {
  pinMode(MAX485_DE_RE, OUTPUT);
  digitalWrite(MAX485_DE_RE, LOW);

  Serial.begin(115200);
  Serial2.begin(BAUD_RATE, SERIAL_8N1, RX_PIN, TX_PIN);

  node.preTransmission(preTransmission);
  node.postTransmission(postTransmission);

  delay(500);
  printMenu();
}

void loop() {
  if (Serial.available()) {
    char cmd = Serial.read();
    while (Serial.available()) Serial.read(); // Flush extra characters

    if (cmd == '1') {
      scanAddresses();
      printMenu();
    } else if (cmd == '2') {
      changeAddress();
      printMenu();
    } else if (cmd == '3') {
      calibratePh();
      printMenu();
    } else if (cmd == '4') {
      readSensorData();
      printMenu();
    } else if (cmd == '5') {
      setTempSensorMode();
      printMenu();
    } else if (cmd == '6') {
      readTemperatureOnly();
      printMenu();
    }
  }
}
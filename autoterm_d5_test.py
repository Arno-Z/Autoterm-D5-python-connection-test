#!/usr/bin/env python3
"""
Autoterm D5 Protocol Investigation Script
==========================================

Purpose: Investigate status response bytes 16-17 for potential
         Pierburg circulation pump speed data on the Flow 5D liquid heater.

Usage:
    python autoterm_d5_test.py --port /dev/ttyUSB0
    python autoterm_d5_test.py --port COM3 --duration 600

During test, press:
    P - Mark pump sound change
    B - Mark burner sound change  
    S - Add custom observation
    Q - Quit and save log
    1-9 - Quick note: perceived pump speed level

Author: Arno's Campervan Project
Date: February 2025
License: MIT
"""

import serial
import serial.tools.list_ports
import time
import sys
import os
import argparse
import threading
from datetime import datetime
from typing import Optional, Tuple, List, Dict, Any
from dataclasses import dataclass, field
from enum import IntEnum

# -----------------------------------------------------------------------------
# Protocol Constants
# -----------------------------------------------------------------------------

DEFAULT_BAUD_RATE = 2400  # D5 air heater default
# Flow 5D with Comfort Control may use 19200
PREAMBLE = 0xAA
DEVICE_CONTROLLER = 0x03
DEVICE_HEATER = 0x04

# Command IDs
CMD_START = 0x01
CMD_GET_SETTINGS = 0x02
CMD_STOP = 0x03
CMD_DIAGNOSTIC = 0x07  # Diagnostic/component test mode
CMD_DIAGNOSTIC_ALT = 0x0E  # Alternative diagnostic (Gemini suggestion)
CMD_STATUS = 0x0F
CMD_PANEL_TEMP = 0x11

# Diagnostic component IDs
COMPONENT_PUMP = 0x03

# Temperature mode
MODE_TEMPERATURE = 0x01
MODE_POWER = 0x04  # Does NOT work on D5!


class OPState(IntEnum):
    """Operating states from byte 14 of status response"""
    OFF = 0x00
    START = 0x01
    IGNITE = 0x02  # Ignition phase
    RUNNING = 0x04
    COOLING = 0x05
    TESTING = 0x06  # Pump test during startup
    VENTILATION = 0x08
    WARMUP = 0x0A  # Warming up after ignition
    STARTUP_PUMP = 0x0C  # High pump RPM phase during startup
    STABILIZE = 0x0D  # Stabilizing / transitional state
    PREHEAT = 0x0E  # Preheating phase
    VENT = 0x0F  # Ventilation / cooldown before shutdown
    SHUTDOWN = 0x11  # Shutdown/error state?
    STANDBY = 0x19  # Standby / waiting state
    BOOT = 0x29  # Initial boot state with high pump RPM


@dataclass
class StatusResponse:
    """Parsed status response from D5"""
    raw: bytes
    timestamp: datetime
    
    # Known fields
    state_code: int = 0
    modulation: int = 0
    error_byte5: int = 0
    error_byte6: int = 0
    error_byte7: int = 0
    voltage: float = 0.0
    ambient_temp: int = 0  # Ambient/intake air temp sensor (payload[8])
    op_state: int = 0

    # Temperature fields (under investigation)
    fluid_temp: int = 0  # Candidate 1: payload[11] - was reading 88 when display showed 60
    fluid_temp_alt: int = 0  # Candidate 2: payload[3] - was reading 58 when display showed 60
    byte17_get: int = 0  # Unknown - often 0xFF or 0x00 on D5

    # Pump speed candidates
    pump_byte15: int = 0  # payload[15] - our observation: 1-20 range
    pump_byte16: int = 0  # payload[16] - counter/timer

    # Gemini's Flow 5D interpretation (alternative)
    gemini_liquid_temp: int = 0  # payload[6] - Gemini says this is liquid temp
    gemini_pump_pct: int = 0  # payload[11] - Gemini says this is pump speed %
    gemini_voltage: float = 0.0  # payload[9:10] as 16-bit
    
    # Fuel pump
    fuel_pump_hz: float = 0.0
    fuel_pump_measured: float = 0.0
    glow_current: int = 0
    
    # All bytes for analysis
    all_bytes: List[int] = field(default_factory=list)


@dataclass  
class TestPhase:
    """Test phase definition"""
    name: str
    duration_sec: int
    target_temp: Optional[int]
    description: str


@dataclass
class UserEvent:
    """User-marked event during test"""
    timestamp: datetime
    event_type: str
    note: str


# -----------------------------------------------------------------------------
# CRC16-MODBUS Implementation
# -----------------------------------------------------------------------------

def calculate_crc16(data: bytes) -> int:
    """
    Calculate CRC16-MODBUS checksum.
    Polynomial: 0xA001, Init: 0xFFFF
    """
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            if crc & 0x0001:
                crc = (crc >> 1) ^ 0xA001
            else:
                crc >>= 1
    return crc


def verify_crc(message: bytes) -> bool:
    """Verify CRC of received message (big-endian)"""
    if len(message) < 7:
        return False
    data = message[:-2]
    received_crc = (message[-2] << 8) | message[-1]  # Big-endian
    calculated_crc = calculate_crc16(data)
    return received_crc == calculated_crc


def build_message(cmd_id: int, payload: bytes = b'') -> bytes:
    """Build complete message with header and CRC"""
    # Header: AA 03 LEN 00 CMD
    header = bytes([PREAMBLE, DEVICE_CONTROLLER, len(payload), 0x00, cmd_id])
    data = header + payload
    crc = calculate_crc16(data)
    # Append CRC as big-endian
    return data + bytes([crc >> 8, crc & 0xFF])


# -----------------------------------------------------------------------------
# Command Builders
# -----------------------------------------------------------------------------

def cmd_status_request() -> bytes:
    """Build status request command (0x0F)"""
    return build_message(CMD_STATUS)


def cmd_start_temperature(target_temp: int, power_level: int = 9) -> bytes:
    """
    Build start command with temperature target.
    
    Args:
        target_temp: Target temperature 30-90°C
        power_level: Max power level 0-9 (default 9)
    """
    target_temp = max(30, min(90, target_temp))
    power_level = max(0, min(9, power_level))
    
    # Payload: FF FF 01 TEMP 00 POWER
    payload = bytes([0xFF, 0xFF, MODE_TEMPERATURE, target_temp, 0x00, power_level])
    return build_message(CMD_START, payload)


def cmd_stop() -> bytes:
    """Build stop/shutdown command (0x03)"""
    return build_message(CMD_STOP)


def cmd_get_settings() -> bytes:
    """
    Request current settings (Command 0x02).
    Format: AA 03 00 00 02 [CRC]
    """
    return build_message(CMD_GET_SETTINGS)


def cmd_set_pump_pwm(percent: int) -> bytes:
    """
    Set pump PWM max via Diagnostic mode (Command 0x07).

    Format: AA 03 02 00 07 03 [Speed] [CRC]
    - 03 = Component ID for pump
    - Speed: 0-100 (0x00-0x64) as percentage

    Default is 0x64 (100%), Alde recommends 0x1E-0x32 (30-50%).
    """
    percent = max(0, min(100, percent))
    payload = bytes([COMPONENT_PUMP, percent])
    return build_message(CMD_DIAGNOSTIC, payload)


def cmd_write_settings(pump_percent: int) -> bytes:
    """
    Write settings via Command 0x02 (EEPROM write).

    Format: AA 03 [Len] 00 02 [Settings payload] [CRC]
    Trying to write pump PWM value.
    """
    percent = max(0, min(100, pump_percent))
    # Try simple payload: just the pump value
    # Position might need adjustment based on actual EEPROM layout
    payload = bytes([percent])
    return build_message(CMD_GET_SETTINGS, payload)


def cmd_set_pump_pwm_alt(percent: int) -> bytes:
    """
    Set pump PWM via alternative Diagnostic mode (Command 0x0E).

    Format: AA 03 02 00 0E 03 [Speed] [CRC]
    - 03 = Component ID for pump
    - Speed: 0-100 (0x00-0x64) as percentage

    Gemini suggested both 0x07 and 0x0E for diagnostic control.
    """
    percent = max(0, min(100, percent))
    payload = bytes([COMPONENT_PUMP, percent])
    return build_message(CMD_DIAGNOSTIC_ALT, payload)


# -----------------------------------------------------------------------------
# Response Parser
# -----------------------------------------------------------------------------

def parse_status_response(data: bytes, timestamp: datetime) -> Optional[StatusResponse]:
    """
    Parse status response from D5.
    
    Expected format:
    AA 04 12 00 0F [18 bytes payload] [CRC_HI] [CRC_LO]
    """
    if not verify_crc(data):
        return None
    
    if len(data) < 7:
        return None
        
    if data[0] != PREAMBLE:
        return None

    # Accept device 0x04 (heater) or 0x00 (also seen in responses)
    if data[1] not in (DEVICE_HEATER, 0x00):
        return None
    
    payload_len = data[2]
    if len(data) != 5 + payload_len + 2:
        return None
    
    cmd_id = data[4]
    if cmd_id != CMD_STATUS:
        return None
    
    payload = data[5:5+payload_len]
    
    response = StatusResponse(
        raw=data,
        timestamp=timestamp,
        all_bytes=list(payload)
    )
    
    # Parse known fields (indices are within payload, not full message)
    if len(payload) >= 1:
        response.state_code = payload[0]
    if len(payload) >= 2:
        response.modulation = payload[1]
    if len(payload) >= 3:
        response.error_byte5 = payload[0]  # Actually byte 5 of full message
    if len(payload) >= 4:
        response.error_byte6 = payload[1]
    if len(payload) >= 5:
        response.error_byte7 = payload[2]
    
    # Voltage at payload index 6 (byte 11 of full message)
    if len(payload) >= 7:
        response.voltage = payload[6] / 10.0
    
    # Ambient/intake temp at payload index 8 (byte 13)
    if len(payload) >= 9:
        response.ambient_temp = payload[8]
    
    # OPState at payload index 9 (byte 14)
    if len(payload) >= 10:
        response.op_state = payload[9]
    
    # Candidate fluid temps
    if len(payload) >= 4:
        response.fluid_temp_alt = payload[3]  # Candidate 2: closer to factory display
    if len(payload) >= 12:
        response.fluid_temp = payload[11]  # Candidate 1: original assumption
    if len(payload) >= 13:
        response.byte17_get = payload[12]
    
    # Fuel pump at payload index 14 (byte 19)
    if len(payload) >= 15:
        response.fuel_pump_hz = payload[14] / 100.0
    
    # Fuel pump measured at payload index 16 (byte 21)
    if len(payload) >= 17:
        response.fuel_pump_measured = payload[16] / 100.0
    
    # Glow current at payload index 17 (byte 22)
    if len(payload) >= 18:
        response.glow_current = payload[17]

    # Pump speed candidates
    if len(payload) >= 16:
        response.pump_byte15 = payload[15]
    if len(payload) >= 17:
        response.pump_byte16 = payload[16]

    # Gemini's Flow 5D interpretation
    if len(payload) >= 7:
        response.gemini_liquid_temp = payload[6]
    if len(payload) >= 11:
        response.gemini_voltage = ((payload[9] << 8) | payload[10]) / 100.0 if len(payload) >= 11 else 0.0
    if len(payload) >= 12:
        response.gemini_pump_pct = payload[11]
    
    return response


# -----------------------------------------------------------------------------
# Serial Communication
# -----------------------------------------------------------------------------

class D5Connection:
    """Handles serial communication with D5 heater"""
    
    def __init__(self, port: str, baud_rate: int = DEFAULT_BAUD_RATE, timeout: float = 0.5):
        self.port = port
        self.baud_rate = baud_rate
        self.timeout = timeout
        self.serial: Optional[serial.Serial] = None
        
    def connect(self) -> bool:
        """Open serial connection"""
        try:
            self.serial = serial.Serial(
                port=self.port,
                baudrate=self.baud_rate,
                bytesize=serial.EIGHTBITS,
                parity=serial.PARITY_NONE,
                stopbits=serial.STOPBITS_ONE,
                timeout=self.timeout
            )
            time.sleep(0.1)  # Allow connection to stabilize
            return True
        except serial.SerialException as e:
            print(f"Error opening {self.port}: {e}")
            return False
    
    def disconnect(self):
        """Close serial connection"""
        if self.serial and self.serial.is_open:
            self.serial.close()
    
    def send_command(self, cmd: bytes) -> Optional[bytes]:
        """Send command and wait for response"""
        if not self.serial or not self.serial.is_open:
            return None
        
        # Clear buffers
        self.serial.reset_input_buffer()
        self.serial.reset_output_buffer()
        
        # Send command
        self.serial.write(cmd)
        self.serial.flush()
        
        # Wait for response
        time.sleep(0.05)  # Small delay before reading
        
        # Read response - look for 0xAA preamble
        response = bytearray()
        start_time = time.time()
        
        while time.time() - start_time < self.timeout:
            if self.serial.in_waiting > 0:
                byte = self.serial.read(1)
                if len(byte) == 0:
                    continue
                    
                if len(response) == 0:
                    if byte[0] == PREAMBLE:
                        response.append(byte[0])
                else:
                    response.append(byte[0])
                    
                    # Check if we have enough for length byte
                    if len(response) >= 3:
                        payload_len = response[2]
                        expected_len = 5 + payload_len + 2  # header + payload + CRC
                        
                        if len(response) >= expected_len:
                            return bytes(response)
            else:
                time.sleep(0.01)
        
        return bytes(response) if response else None


# -----------------------------------------------------------------------------
# Auto-Detection
# -----------------------------------------------------------------------------

def list_serial_ports() -> List[Tuple[str, str]]:
    """
    List all available serial ports.

    Returns:
        List of (port, description) tuples
    """
    ports = serial.tools.list_ports.comports()
    return [(p.device, p.description) for p in ports]


def detect_autoterm_d5(baud_rate: int = DEFAULT_BAUD_RATE, timeout: float = 1.0) -> Optional[str]:
    """
    Scan all available serial ports and attempt to identify an Autoterm D5.

    Sends a status request to each port and checks for a valid D5 response.

    Args:
        baud_rate: Baud rate to use (2400 for D5, 19200 for Flow 5D)
        timeout: Timeout in seconds for each port attempt

    Returns:
        Port name if D5 found, None otherwise
    """
    ports = list_serial_ports()

    if not ports:
        print("No serial ports found.")
        return None

    print(f"Found {len(ports)} serial port(s):")
    for port, desc in ports:
        print(f"  - {port}: {desc}")
    print()

    print("Scanning for Autoterm D5...")

    for port, desc in ports:
        print(f"  Trying {port}...", end=' ', flush=True)

        try:
            # Open connection with D5 settings
            ser = serial.Serial(
                port=port,
                baudrate=baud_rate,
                bytesize=serial.EIGHTBITS,
                parity=serial.PARITY_NONE,
                stopbits=serial.STOPBITS_ONE,
                timeout=timeout
            )

            time.sleep(0.1)  # Allow connection to stabilize

            # Clear buffers
            ser.reset_input_buffer()
            ser.reset_output_buffer()

            # Send status request
            cmd = cmd_status_request()
            ser.write(cmd)
            ser.flush()

            # Wait for response
            time.sleep(0.1)

            # Try to read response
            response = bytearray()
            start_time = time.time()

            while time.time() - start_time < timeout:
                if ser.in_waiting > 0:
                    byte = ser.read(1)
                    if len(byte) == 0:
                        continue

                    if len(response) == 0:
                        if byte[0] == PREAMBLE:
                            response.append(byte[0])
                    else:
                        response.append(byte[0])

                        # Check if we have enough for length byte
                        if len(response) >= 3:
                            payload_len = response[2]
                            expected_len = 5 + payload_len + 2

                            if len(response) >= expected_len:
                                break
                else:
                    time.sleep(0.01)

            ser.close()

            # Validate response
            if response:
                response_bytes = bytes(response)

                # Check for valid D5 status response
                if (len(response_bytes) >= 7 and
                    response_bytes[0] == PREAMBLE and
                    response_bytes[1] == DEVICE_HEATER and
                    response_bytes[4] == CMD_STATUS and
                    verify_crc(response_bytes)):

                    print(f"FOUND Autoterm D5!")
                    return port
                else:
                    print("response invalid")
            else:
                print("no response")

        except serial.SerialException as e:
            print(f"error: {e}")
        except Exception as e:
            print(f"error: {e}")

    print("\nNo Autoterm D5 found on any port.")
    return None


# -----------------------------------------------------------------------------
# Test Logger
# -----------------------------------------------------------------------------

class TestLogger:
    """Logs test data and user events"""
    
    def __init__(self, filename: str):
        self.filename = filename
        self.file = open(filename, 'w')
        self.responses: List[StatusResponse] = []
        self.user_events: List[UserEvent] = []
        self.phase_markers: List[Tuple[datetime, str]] = []
        
        self._write_header()
    
    def _write_header(self):
        """Write log file header"""
        self.file.write("=" * 70 + "\n")
        self.file.write("Autoterm D5 Protocol Investigation Log\n")
        self.file.write(f"Started: {datetime.now().isoformat()}\n")
        self.file.write("=" * 70 + "\n\n")
        self.file.write("Investigation Target: Bytes 16-17 (potential pump speed data)\n")
        self.file.write("Baud Rate: 2400, CRC: CRC16-MODBUS Big-Endian\n\n")
        self.file.flush()
    
    def log_tx(self, data: bytes, tail_mode: bool = False):
        """Log transmitted data"""
        ts = datetime.now()
        hex_str = ' '.join(f'{b:02X}' for b in data)
        line = f"[{ts.strftime('%H:%M:%S.%f')[:-3]}] TX: {hex_str}\n"
        self.file.write(line)
        self.file.flush()
        if tail_mode:
            # Decode TX command
            cmd_name = self._decode_tx_command(data)
            print(f"\033[94m[{ts.strftime('%H:%M:%S')}] TX: {cmd_name}\033[0m")

    def log_rx(self, data: bytes, tail_mode: bool = False):
        """Log received data"""
        ts = datetime.now()
        hex_str = ' '.join(f'{b:02X}' for b in data)
        line = f"[{ts.strftime('%H:%M:%S.%f')[:-3]}] RX: {hex_str}\n"
        self.file.write(line)
        self.file.flush()

    def _decode_tx_command(self, data: bytes) -> str:
        """Decode transmitted command for tail mode display"""
        if len(data) < 5:
            return f"Unknown ({' '.join(f'{b:02X}' for b in data)})"

        cmd_id = data[4]
        if cmd_id == CMD_STATUS:
            return "STATUS_REQUEST"
        elif cmd_id == CMD_START:
            if len(data) >= 10:
                temp = data[8]
                power = data[10] if len(data) > 10 else '?'
                return f"START temp={temp}°C power={power}"
            return "START"
        elif cmd_id == CMD_STOP:
            return "STOP"
        elif cmd_id == CMD_GET_SETTINGS:
            return "GET_SETTINGS"
        elif cmd_id == CMD_PANEL_TEMP:
            return "PANEL_TEMP"
        else:
            return f"CMD_0x{cmd_id:02X}"

    def log_parsed_tail(self, response: 'StatusResponse'):
        """Log parsed response in tail mode (decoded format)"""
        ts = response.timestamp
        try:
            op_name = OPState(response.op_state).name
        except ValueError:
            op_name = f"0x{response.op_state:02X}"

        line = (
            f"\033[92m[{ts.strftime('%H:%M:%S')}] RX: "
            f"State={op_name} V={response.voltage:.1f}V Amb={response.ambient_temp}°C "
            f"F1={response.fluid_temp} F2={response.fluid_temp_alt} "
            f"P15={response.pump_byte15} P16={response.pump_byte16} "
            f"Mod={response.modulation}\033[0m"
        )
        print(line)
    
    def log_parsed(self, response: StatusResponse):
        """Log parsed response with key fields highlighted"""
        self.responses.append(response)
        
        ts = response.timestamp
        
        # Get OPState name
        try:
            op_name = OPState(response.op_state).name
        except ValueError:
            op_name = f"0x{response.op_state:02X}"
        
        line = (
            f"[{ts.strftime('%H:%M:%S.%f')[:-3]}] PARSED: "
            f"OPState={op_name} "
            f"Volt={response.voltage:.1f}V "
            f"Amb={response.ambient_temp}°C "
            f"F1={response.fluid_temp}°C F2={response.fluid_temp_alt}°C "
            f"Mod={response.modulation} "
            f"FuelHz={response.fuel_pump_hz:.2f}\n"
        )
        self.file.write(line)
        
        # Also log all bytes for analysis
        bytes_line = f"           ALL: {' '.join(f'{b:02X}' for b in response.all_bytes)}\n"
        self.file.write(bytes_line)
        self.file.flush()
    
    def log_user_event(self, event_type: str, note: str = ""):
        """Log user-marked event"""
        ts = datetime.now()
        event = UserEvent(timestamp=ts, event_type=event_type, note=note)
        self.user_events.append(event)
        
        line = f"[{ts.strftime('%H:%M:%S.%f')[:-3]}] *** USER: {event_type}"
        if note:
            line += f" - {note}"
        line += " ***\n"
        self.file.write(line)
        self.file.flush()
        
        # Print to console too
        print(f"\n>>> Marked: {event_type} {note}")
    
    def log_phase(self, phase: TestPhase):
        """Log phase transition"""
        ts = datetime.now()
        self.phase_markers.append((ts, phase.name))
        
        line = f"\n{'='*70}\n"
        line += f"[{ts.strftime('%H:%M:%S')}] PHASE: {phase.name}\n"
        line += f"Description: {phase.description}\n"
        if phase.target_temp:
            line += f"Target Temperature: {phase.target_temp}°C\n"
        line += f"{'='*70}\n\n"
        
        self.file.write(line)
        self.file.flush()
        
        print(f"\n{'='*50}")
        print(f"PHASE: {phase.name}")
        print(f"{phase.description}")
        if phase.target_temp:
            print(f"Target: {phase.target_temp}°C")
        print(f"{'='*50}\n")
    
    def log_error(self, msg: str):
        """Log error message"""
        ts = datetime.now()
        line = f"[{ts.strftime('%H:%M:%S.%f')[:-3]}] ERROR: {msg}\n"
        self.file.write(line)
        self.file.flush()
        print(f"ERROR: {msg}")
    
    def generate_summary(self):
        """Generate analysis summary at end of test"""
        self.file.write("\n\n")
        self.file.write("=" * 70 + "\n")
        self.file.write("ANALYSIS SUMMARY\n")
        self.file.write("=" * 70 + "\n\n")
        
        if not self.responses:
            self.file.write("No valid responses captured.\n")
            return
        
        # Temperature analysis
        fluid_temps = [r.fluid_temp for r in self.responses]
        ambient_temps = [r.ambient_temp for r in self.responses]

        self.file.write("TEMPERATURE DATA:\n")
        self.file.write("-" * 40 + "\n")
        self.file.write(f"Fluid Temp: min={min(fluid_temps)}°C, max={max(fluid_temps)}°C, "
                       f"unique values: {len(set(fluid_temps))}\n")
        self.file.write(f"Ambient Temp: min={min(ambient_temps)}°C, max={max(ambient_temps)}°C, "
                       f"unique values: {len(set(ambient_temps))}\n")

        # Check if temps changed
        fluid_changed = len(set(fluid_temps)) > 1
        ambient_changed = len(set(ambient_temps)) > 1

        self.file.write(f"\nFluid temp changed during test: {'YES' if fluid_changed else 'NO'}\n")
        self.file.write(f"Ambient temp changed during test: {'YES' if ambient_changed else 'NO'}\n")
        
        # Correlation with user events
        self.file.write(f"\nUser Events Recorded: {len(self.user_events)}\n")
        for event in self.user_events:
            self.file.write(f"  - {event.timestamp.strftime('%H:%M:%S')}: {event.event_type} {event.note}\n")
        
        # Phase analysis
        self.file.write(f"\nPhase Markers: {len(self.phase_markers)}\n")
        
        # OPState distribution
        op_states = [r.op_state for r in self.responses]
        op_counts = {}
        for op in op_states:
            try:
                name = OPState(op).name
            except ValueError:
                name = f"0x{op:02X}"
            op_counts[name] = op_counts.get(name, 0) + 1
        
        self.file.write(f"\nOPState Distribution:\n")
        for name, count in sorted(op_counts.items(), key=lambda x: -x[1]):
            self.file.write(f"  {name}: {count} samples\n")
        
        # Voltage stats
        voltages = [r.voltage for r in self.responses]
        self.file.write(f"\nVoltage: min={min(voltages):.1f}V, max={max(voltages):.1f}V, "
                       f"avg={sum(voltages)/len(voltages):.1f}V\n")
        
        # Conclusion
        self.file.write("\n" + "=" * 70 + "\n")
        self.file.write("CONCLUSION:\n")
        self.file.write("-" * 40 + "\n")

        if fluid_changed:
            self.file.write("Fluid temperature varied during test as expected.\n")
        if ambient_changed:
            self.file.write("Ambient temperature varied during test.\n")

        self.file.write("=" * 70 + "\n")
        self.file.flush()

        # Print summary to console
        print("\n" + "=" * 50)
        print("TEST COMPLETE - SUMMARY")
        print("=" * 50)
        print(f"Responses captured: {len(self.responses)}")
        print(f"User events: {len(self.user_events)}")
        print(f"Fluid temp: {min(fluid_temps)}°C - {max(fluid_temps)}°C ({'CHANGED' if fluid_changed else 'constant'})")
        print(f"Ambient temp: {min(ambient_temps)}°C - {max(ambient_temps)}°C ({'CHANGED' if ambient_changed else 'constant'})")
        print(f"\nFull log saved to: {self.filename}")
    
    def close(self):
        """Close log file"""
        self.file.close()


# -----------------------------------------------------------------------------
# Input Handler (Non-blocking)
# -----------------------------------------------------------------------------

class InputHandler:
    """Handle keyboard input in separate thread"""
    
    def __init__(self, logger: TestLogger):
        self.logger = logger
        self.running = True
        self.quit_requested = False
        self._thread: Optional[threading.Thread] = None
    
    def start(self):
        """Start input handling thread"""
        self._thread = threading.Thread(target=self._input_loop, daemon=True)
        self._thread.start()
    
    def stop(self):
        """Stop input handling"""
        self.running = False
    
    def _input_loop(self):
        """Input handling loop"""
        print("\nInput controls:")
        print("  P = Mark pump sound change")
        print("  B = Mark burner sound change")
        print("  S = Add custom note")
        print("  Q = Quit test")
        print("  1-9 = Quick pump speed estimate")
        print()
        
        while self.running:
            try:
                # Simple blocking input - works cross-platform
                if sys.stdin in select.select([sys.stdin], [], [], 0.1)[0]:
                    key = sys.stdin.read(1).upper()
                    self._handle_key(key)
            except:
                # Fallback for Windows or other issues
                time.sleep(0.1)
    
    def _handle_key(self, key: str):
        """Handle single keypress"""
        if key == 'P':
            self.logger.log_user_event("PUMP_CHANGE", "Pump sound changed")
        elif key == 'B':
            self.logger.log_user_event("BURNER_CHANGE", "Burner sound changed")
        elif key == 'S':
            print("Enter note: ", end='', flush=True)
            note = input()
            self.logger.log_user_event("NOTE", note)
        elif key == 'Q':
            self.quit_requested = True
            self.running = False
        elif key in '123456789':
            self.logger.log_user_event("PUMP_LEVEL", f"Estimated pump speed: {key}/9")


# Try to import select for non-blocking input
try:
    import select
    HAS_SELECT = True
except ImportError:
    HAS_SELECT = False


# Simpler input handler for Windows compatibility
class SimpleInputHandler:
    """Simplified input handler using msvcrt on Windows"""

    def __init__(self, logger: TestLogger, connection: 'D5Connection' = None):
        self.logger = logger
        self.connection = connection
        self.quit_requested = False
        self.tail_mode = False
        self.heater_running = False
        self.current_target_temp = 0

    def check_input(self) -> Optional[str]:
        """Check for and handle any pending input. Returns command if action needed."""
        try:
            if sys.platform == 'win32':
                import msvcrt
                if msvcrt.kbhit():
                    key = msvcrt.getch()
                    # Check for ESC
                    if key == b'\x1b':
                        return self._handle_key('ESC')
                    return self._handle_key(key.decode('utf-8', errors='ignore').upper())
            elif HAS_SELECT:
                if sys.stdin in select.select([sys.stdin], [], [], 0)[0]:
                    key = sys.stdin.read(1)
                    # Check for ESC
                    if key == '\x1b':
                        return self._handle_key('ESC')
                    return self._handle_key(key.upper())
        except:
            pass
        return None

    def _handle_key(self, key: str) -> Optional[str]:
        """Handle single keypress. Returns command string if action needed."""
        if key == 'P':
            self.logger.log_user_event("PUMP_CHANGE", "Pump sound changed")
        elif key == 'B':
            self.logger.log_user_event("BURNER_CHANGE", "Burner sound changed")
        elif key == 'Q':
            self.quit_requested = True
            print("\n>>> Quit requested...")
            return 'QUIT'
        elif key == 'T':
            if not self.tail_mode:
                self.tail_mode = True
                print("\n>>> TAIL MODE ON - showing raw communication (ESC to stop)")
                self.logger.log_user_event("TAIL_START", "Tail mode enabled")
        elif key == 'ESC':
            if self.tail_mode:
                self.tail_mode = False
                print("\n>>> TAIL MODE OFF")
                self.logger.log_user_event("TAIL_END", "Tail mode disabled")
        elif key == '0':
            # Stop heater
            print("\n>>> Sending STOP command...")
            self.logger.log_user_event("STOP_CMD", "User requested heater stop")
            self.heater_running = False
            self.current_target_temp = 0
            return 'STOP'
        elif key in '3456789':
            # Start heater at temperature (3=30°C, 4=40°C, etc.)
            temp = int(key) * 10
            print(f"\n>>> Starting heater at {temp}°C...")
            self.logger.log_user_event("START_CMD", f"User requested start at {temp}°C")
            self.heater_running = True
            self.current_target_temp = temp
            return f'START:{temp}'
        elif key in '12':
            # 1 and 2 are too low (min is 30°C), use for pump level notes instead
            self.logger.log_user_event("PUMP_LEVEL", f"Estimated pump speed: {key}/9")
        elif key == 'R':
            # Read current settings
            print("\n>>> Reading settings (CMD 0x02)...")
            self.logger.log_user_event("GET_SETTINGS", "Requesting current settings")
            return 'GET_SETTINGS'
        elif key == 'W':
            # Write pump PWM to 30% via CMD 0x07
            print("\n>>> Setting pump PWM to 30% (CMD 0x07)...")
            self.logger.log_user_event("SET_PUMP", "Setting pump PWM to 30% via CMD 0x07")
            return 'SET_PUMP:30'
        elif key == 'E':
            # Write pump PWM to 30% via CMD 0x0E (alternative)
            print("\n>>> Setting pump PWM to 30% (CMD 0x0E)...")
            self.logger.log_user_event("SET_PUMP_ALT", "Setting pump PWM to 30% via CMD 0x0E")
            return 'SET_PUMP_ALT:30'
        return None

    def print_help(self):
        """Print available commands"""
        print("\n" + "=" * 50)
        print("COMMANDS:")
        print("  3-9  = Start heater (30-90°C)")
        print("  0    = Stop heater")
        print("  R    = Read settings (CMD 0x02)")
        print("  W    = Set pump PWM to 30% (CMD 0x07)")
        print("  E    = Set pump PWM to 30% (CMD 0x0E)")
        print("  T    = Start tail mode (show raw data)")
        print("  ESC  = Stop tail mode")
        print("  P    = Mark pump sound change")
        print("  B    = Mark burner sound change")
        print("  1-2  = Note pump speed level")
        print("  Q    = Quit and save log")
        print("=" * 50 + "\n")


# -----------------------------------------------------------------------------
# Test Runner
# -----------------------------------------------------------------------------

class D5TestRunner:
    """Main test orchestrator - Interactive mode"""

    def __init__(self, port: str, baud_rate: int = DEFAULT_BAUD_RATE, duration: int = 600):
        self.port = port
        self.baud_rate = baud_rate
        self.duration = duration
        self.connection = D5Connection(port, baud_rate)

        # Generate log filename
        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.log_filename = f"autoterm_d5_test_{timestamp}.log"
        self.logger = TestLogger(self.log_filename)

        self.input_handler = SimpleInputHandler(self.logger, self.connection)
        self.last_keepalive = time.time()
        self.keepalive_interval = 10  # Resend start command every 10 seconds

    def run(self):
        """Run interactive test session"""
        print(f"\nAutoterm D5 Protocol Investigation - Interactive Mode")
        print(f"Port: {self.port}")
        print(f"Baud rate: {self.baud_rate}")
        print(f"Log file: {self.log_filename}")

        # Connect
        print("\nConnecting to D5...")
        if not self.connection.connect():
            print("Failed to connect!")
            return False

        print("Connected!")
        self.input_handler.print_help()

        try:
            self._run_interactive()
        except KeyboardInterrupt:
            print("\n\nInterrupted by user (Ctrl+C)")
        finally:
            # Note: We do NOT stop the heater on exit - heater operates independently
            # and user may want to restart the tool while heater continues running

            # Generate summary
            self.logger.generate_summary()
            self.logger.close()

            # Disconnect
            self.connection.disconnect()

        return True

    def _run_interactive(self):
        """Run interactive command loop"""
        print("Polling status... (commands active)")
        print()

        while not self.input_handler.quit_requested:
            # Check for user input and handle commands
            command = self.input_handler.check_input()

            if command:
                if command == 'QUIT':
                    break
                elif command == 'STOP':
                    self._send_stop()
                elif command.startswith('START:'):
                    temp = int(command.split(':')[1])
                    self._send_start(temp)
                elif command == 'GET_SETTINGS':
                    self._get_settings()
                elif command.startswith('SET_PUMP:'):
                    percent = int(command.split(':')[1])
                    self._set_pump(percent)
                elif command.startswith('SET_PUMP_ALT:'):
                    percent = int(command.split(':')[1])
                    self._set_pump_alt(percent)

            # Send keep-alive (resend start command) if heater is running
            if self.input_handler.heater_running:
                if time.time() - self.last_keepalive >= self.keepalive_interval:
                    self._send_start(self.input_handler.current_target_temp, quiet=True)
                    self.last_keepalive = time.time()

            # Poll status (no delay - poll as fast as heater responds)
            self._poll_status()

    def _send_start(self, temp: int, quiet: bool = False):
        """Send start command with temperature target"""
        cmd = cmd_start_temperature(temp)
        self.logger.log_tx(cmd, tail_mode=self.input_handler.tail_mode and not quiet)

        response = self.connection.send_command(cmd)
        if response:
            self.logger.log_rx(response, tail_mode=False)
            timestamp = datetime.now()
            parsed = parse_status_response(response, timestamp)
            if parsed and self.input_handler.tail_mode and not quiet:
                self.logger.log_parsed_tail(parsed)
        elif not quiet:
            self.logger.log_error("No response to START command")

    def _send_stop(self):
        """Send stop command"""
        cmd = cmd_stop()
        self.logger.log_tx(cmd, tail_mode=self.input_handler.tail_mode)

        response = self.connection.send_command(cmd)
        if response:
            self.logger.log_rx(response, tail_mode=False)
            timestamp = datetime.now()
            parsed = parse_status_response(response, timestamp)
            if parsed and self.input_handler.tail_mode:
                self.logger.log_parsed_tail(parsed)

    def _get_settings(self):
        """Request current settings (CMD 0x02)"""
        cmd = cmd_get_settings()
        self.logger.log_tx(cmd, tail_mode=True)

        response = self.connection.send_command(cmd)
        if response:
            self.logger.log_rx(response, tail_mode=True)
            hex_str = ' '.join(f'{b:02X}' for b in response)
            print(f"  Settings response: {hex_str}")
        else:
            print("  No response to GET_SETTINGS")

    def _set_pump(self, percent: int):
        """Set pump PWM via diagnostic command (CMD 0x07)"""
        cmd = cmd_set_pump_pwm(percent)
        self.logger.log_tx(cmd, tail_mode=True)
        self.logger.log_user_event("SET_PUMP_CMD", f"Sent pump PWM command: {percent}%")

        response = self.connection.send_command(cmd)
        if response:
            self.logger.log_rx(response, tail_mode=True)
            hex_str = ' '.join(f'{b:02X}' for b in response)
            print(f"  Response: {hex_str}")
        else:
            print("  No response to SET_PUMP")

    def _set_pump_alt(self, percent: int):
        """Set pump PWM via alternative diagnostic command (CMD 0x0E)"""
        cmd = cmd_set_pump_pwm_alt(percent)
        self.logger.log_tx(cmd, tail_mode=True)
        self.logger.log_user_event("SET_PUMP_ALT_CMD", f"Sent pump PWM command via 0x0E: {percent}%")

        response = self.connection.send_command(cmd)
        if response:
            self.logger.log_rx(response, tail_mode=True)
            hex_str = ' '.join(f'{b:02X}' for b in response)
            print(f"  Response: {hex_str}")
        else:
            print("  No response to SET_PUMP (0x0E)")

    def _poll_status(self):
        """Poll for status and log response"""
        cmd = cmd_status_request()
        self.logger.log_tx(cmd, tail_mode=self.input_handler.tail_mode)

        response = self.connection.send_command(cmd)

        if response:
            timestamp = datetime.now()
            parsed = parse_status_response(response, timestamp)

            if parsed:
                self.logger.log_parsed(parsed)

                # Tail mode: show decoded response
                if self.input_handler.tail_mode:
                    self.logger.log_parsed_tail(parsed)
                else:
                    # Normal mode: compact status line
                    try:
                        op_name = OPState(parsed.op_state).name
                    except ValueError:
                        op_name = f"0x{parsed.op_state:02X}"

                    status = "ON" if self.input_handler.heater_running else "OFF"
                    temp_target = f"{self.input_handler.current_target_temp}°C" if self.input_handler.heater_running else "--"

                    print(f"\r[{status} {temp_target}] {op_name:10} | "
                          f"V={parsed.voltage:.1f} gV={parsed.gemini_voltage:.2f} | "
                          f"T={parsed.fluid_temp} gT={parsed.gemini_liquid_temp} | "
                          f"P={parsed.pump_byte15} gP={parsed.gemini_pump_pct}  ", end='', flush=True)
            else:
                self.logger.log_error(f"Failed to parse response: {response.hex()}")
        else:
            self.logger.log_error("No response to status request")


# -----------------------------------------------------------------------------
# Quick Monitor Mode (no temperature changes)
# -----------------------------------------------------------------------------

def quick_monitor(port: str, baud_rate: int = DEFAULT_BAUD_RATE, duration: int = 60):
    """
    Quick monitoring mode - just poll status without changing heater state.
    Useful for observing current behavior without affecting heater.
    Supports T for tail mode, Q to quit, P/B for event markers.
    """
    print(f"\nQuick Monitor Mode")
    print(f"Port: {port}")
    print(f"Baud rate: {baud_rate}")
    print(f"Duration: {duration} seconds")
    print("This mode only monitors - does not send start/stop commands\n")

    connection = D5Connection(port, baud_rate)

    if not connection.connect():
        print("Failed to connect!")
        return

    # Create logger for this session
    timestamp_str = datetime.now().strftime("%Y%m%d_%H%M%S")
    log_filename = f"autoterm_d5_monitor_{timestamp_str}.log"
    logger = TestLogger(log_filename)

    # Simple input handler (no start/stop in monitor mode)
    tail_mode = False
    quit_requested = False

    print("Connected! Monitoring status...")
    print("Commands: T=tail mode, ESC=end tail, P=pump change, B=burner change, Q=quit")
    print(f"Log file: {log_filename}\n")

    def check_monitor_input():
        nonlocal tail_mode, quit_requested
        try:
            if sys.platform == 'win32':
                import msvcrt
                if msvcrt.kbhit():
                    key = msvcrt.getch()
                    if key == b'\x1b':
                        if tail_mode:
                            tail_mode = False
                            print("\n>>> TAIL MODE OFF")
                    else:
                        k = key.decode('utf-8', errors='ignore').upper()
                        if k == 'T':
                            tail_mode = True
                            print("\n>>> TAIL MODE ON (ESC to stop)")
                        elif k == 'Q':
                            quit_requested = True
                        elif k == 'P':
                            logger.log_user_event("PUMP_CHANGE", "Pump sound changed")
                        elif k == 'B':
                            logger.log_user_event("BURNER_CHANGE", "Burner sound changed")
            elif HAS_SELECT:
                if sys.stdin in select.select([sys.stdin], [], [], 0)[0]:
                    key = sys.stdin.read(1)
                    if key == '\x1b':
                        if tail_mode:
                            tail_mode = False
                            print("\n>>> TAIL MODE OFF")
                    else:
                        k = key.upper()
                        if k == 'T':
                            tail_mode = True
                            print("\n>>> TAIL MODE ON (ESC to stop)")
                        elif k == 'Q':
                            quit_requested = True
                        elif k == 'P':
                            logger.log_user_event("PUMP_CHANGE", "Pump sound changed")
                        elif k == 'B':
                            logger.log_user_event("BURNER_CHANGE", "Burner sound changed")
        except:
            pass
        return tail_mode

    try:
        start_time = time.time()

        while time.time() - start_time < duration and not quit_requested:
            # Check input
            current_tail = check_monitor_input()

            cmd = cmd_status_request()
            logger.log_tx(cmd, tail_mode=current_tail)
            response = connection.send_command(cmd)

            if response:
                timestamp = datetime.now()
                parsed = parse_status_response(response, timestamp)

                if parsed:
                    logger.log_parsed(parsed)

                    if current_tail:
                        logger.log_parsed_tail(parsed)
                    else:
                        try:
                            op_name = OPState(parsed.op_state).name
                        except ValueError:
                            op_name = f"0x{parsed.op_state:02X}"

                        print(f"\r[{timestamp.strftime('%H:%M:%S')}] "
                              f"{op_name:10} V={parsed.voltage:5.1f}V "
                              f"Amb={parsed.ambient_temp:3} F1={parsed.fluid_temp:3} F2={parsed.fluid_temp_alt:3} "
                              f"P15={parsed.pump_byte15:3} P16={parsed.pump_byte16:3}  ", end='', flush=True)
                else:
                    print(f"\r[{timestamp.strftime('%H:%M:%S')}] Parse error  ", end='', flush=True)
                    logger.log_error(f"Parse error: {response.hex()}")
            else:
                print(f"\r[{datetime.now().strftime('%H:%M:%S')}] No response  ", end='', flush=True)
                logger.log_error("No response")

            # No delay - poll as fast as heater responds

    except KeyboardInterrupt:
        print("\n\nMonitoring stopped.")
    finally:
        logger.generate_summary()
        logger.close()
        connection.disconnect()
        print(f"\nLog saved to: {log_filename}")


# -----------------------------------------------------------------------------
# Main Entry Point
# -----------------------------------------------------------------------------

def main():
    parser = argparse.ArgumentParser(
        description='Autoterm D5 Protocol Investigation Script',
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
Examples:
  %(prog)s                                  # Auto-detect D5 and run interactive
  %(prog)s --port /dev/ttyUSB0              # Run on specific port
  %(prog)s --monitor                        # Monitor only (no start/stop)
  %(prog)s --list                           # List available serial ports
  %(prog)s --detect                         # Detect D5 without running

Interactive commands:
  3-9   Start heater at 30-90°C (3=30°C, 4=40°C, etc.)
  0     Stop heater
  T     Start tail mode (show decoded communication)
  ESC   Stop tail mode
  P     Mark pump sound change
  B     Mark burner sound change
  1-2   Note pump speed level
  Q     Quit and save log
        """
    )

    parser.add_argument('--port', '-p',
                        help='Serial port (e.g., /dev/ttyUSB0 or COM3). Auto-detects if not specified.')
    parser.add_argument('--baud', '-b', type=int, default=DEFAULT_BAUD_RATE,
                        help=f'Baud rate (default: {DEFAULT_BAUD_RATE}, try 19200 for Flow 5D with Comfort Control)')
    parser.add_argument('--duration', '-d', type=int, default=600,
                        help='Test duration in seconds (default: 600)')
    parser.add_argument('--monitor', '-m', action='store_true',
                        help='Quick monitor mode - only observe, no commands')
    parser.add_argument('--list', '-l', action='store_true',
                        help='List available serial ports and exit')
    parser.add_argument('--detect', action='store_true',
                        help='Detect Autoterm D5 and exit (no test)')

    args = parser.parse_args()

    # List ports mode
    if args.list:
        ports = list_serial_ports()
        if ports:
            print("Available serial ports:")
            for port, desc in ports:
                print(f"  {port}: {desc}")
        else:
            print("No serial ports found.")
        return

    # Detect-only mode
    if args.detect:
        port = detect_autoterm_d5(args.baud)
        if port:
            print(f"\nAutoterm D5 detected on: {port} at {args.baud} baud")
        return

    # Get port (specified or auto-detect)
    port = args.port
    if not port:
        print(f"No port specified, attempting auto-detection at {args.baud} baud...\n")
        port = detect_autoterm_d5(args.baud)
        if not port:
            print("\nUse --port to specify the port manually, or --list to see available ports.")
            return
        print(f"\nUsing detected port: {port}\n")

    if args.monitor:
        quick_monitor(port, args.baud, args.duration)
    else:
        runner = D5TestRunner(port, args.baud, args.duration)
        runner.run()


if __name__ == '__main__':
    main()
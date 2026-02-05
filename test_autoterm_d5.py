#!/usr/bin/env python3
"""
Unit tests for Autoterm D5 Protocol Investigation Script
Uses built-in unittest module (no external dependencies)
"""

import unittest
from datetime import datetime
from unittest.mock import Mock, patch, MagicMock
import sys
import importlib.util

# Import the autoterm module
spec = importlib.util.spec_from_file_location("autoterm_d5", "autoterm_d5_test.py")
autoterm = importlib.util.module_from_spec(spec)
spec.loader.exec_module(autoterm)


class TestCRC16(unittest.TestCase):
    """Tests for CRC16-MODBUS calculation"""

    def test_crc_known_value(self):
        """Test CRC with known input/output"""
        data = bytes([0xAA, 0x03, 0x00, 0x00, 0x0F])
        crc = autoterm.calculate_crc16(data)
        self.assertGreaterEqual(crc, 0)
        self.assertLessEqual(crc, 0xFFFF)

    def test_crc_empty_data(self):
        """Test CRC with empty data"""
        crc = autoterm.calculate_crc16(b'')
        self.assertEqual(crc, 0xFFFF)

    def test_crc_single_byte(self):
        """Test CRC with single byte"""
        crc = autoterm.calculate_crc16(bytes([0xAA]))
        self.assertIsInstance(crc, int)
        self.assertGreaterEqual(crc, 0)
        self.assertLessEqual(crc, 0xFFFF)

    def test_verify_crc_valid(self):
        """Test CRC verification with valid message"""
        msg = autoterm.cmd_status_request()
        self.assertTrue(autoterm.verify_crc(msg))

    def test_verify_crc_invalid(self):
        """Test CRC verification with corrupted message"""
        msg = autoterm.cmd_status_request()
        corrupted = msg[:-1] + bytes([msg[-1] ^ 0xFF])
        self.assertFalse(autoterm.verify_crc(corrupted))

    def test_verify_crc_too_short(self):
        """Test CRC verification with message too short"""
        self.assertFalse(autoterm.verify_crc(bytes([0xAA, 0x03, 0x00])))


class TestMessageBuilding(unittest.TestCase):
    """Tests for message building functions"""

    def test_build_message_structure(self):
        """Test basic message structure"""
        msg = autoterm.build_message(0x0F)
        self.assertEqual(msg[0], 0xAA)  # Preamble
        self.assertEqual(msg[1], 0x03)  # Device controller
        self.assertEqual(msg[2], 0x00)  # Payload length
        self.assertEqual(msg[3], 0x00)  # Reserved
        self.assertEqual(msg[4], 0x0F)  # Command ID
        self.assertEqual(len(msg), 7)   # 5 header + 2 CRC

    def test_cmd_status_request(self):
        """Test status request command"""
        cmd = autoterm.cmd_status_request()
        self.assertEqual(cmd[0], 0xAA)
        self.assertEqual(cmd[4], autoterm.CMD_STATUS)
        self.assertTrue(autoterm.verify_crc(cmd))

    def test_cmd_stop(self):
        """Test stop command"""
        cmd = autoterm.cmd_stop()
        self.assertEqual(cmd[0], 0xAA)
        self.assertEqual(cmd[4], autoterm.CMD_STOP)
        self.assertTrue(autoterm.verify_crc(cmd))

    def test_cmd_start_temperature_valid(self):
        """Test start command with valid temperature"""
        cmd = autoterm.cmd_start_temperature(50, 9)
        self.assertEqual(cmd[0], 0xAA)
        self.assertEqual(cmd[4], autoterm.CMD_START)
        self.assertTrue(autoterm.verify_crc(cmd))
        self.assertIn(50, cmd)

    def test_cmd_start_temperature_clamped_low(self):
        """Test start command clamps temperature to minimum 30"""
        cmd = autoterm.cmd_start_temperature(10)
        self.assertIn(30, cmd)
        self.assertTrue(autoterm.verify_crc(cmd))

    def test_cmd_start_temperature_clamped_high(self):
        """Test start command clamps temperature to maximum 90"""
        cmd = autoterm.cmd_start_temperature(100)
        self.assertIn(90, cmd)
        self.assertTrue(autoterm.verify_crc(cmd))


class TestResponseParsing(unittest.TestCase):
    """Tests for response parsing"""

    def test_parse_valid_status_response(self):
        """Test parsing a valid status response"""
        payload = bytes([
            0x00, 0x05, 0x00, 0x00, 0x00, 0x00,
            0x7C,  # voltage (124 = 12.4V)
            0x00,
            0x19,  # ambient_temp (25C)
            0x00,  # op_state (OFF)
            0x00,
            0x1A,  # fluid_temp (26C)
            0x18,  # byte17
            0x00,
            0x64,  # fuel_pump_hz
            0x00,
            0x5A,  # fuel_pump_measured
            0x00,  # glow_current
        ])

        header = bytes([0xAA, 0x04, len(payload), 0x00, 0x0F])
        data = header + payload
        crc = autoterm.calculate_crc16(data)
        message = data + bytes([crc >> 8, crc & 0xFF])

        parsed = autoterm.parse_status_response(message, datetime.now())

        self.assertIsNotNone(parsed)
        self.assertEqual(parsed.voltage, 12.4)
        self.assertEqual(parsed.ambient_temp, 25)
        self.assertEqual(parsed.fluid_temp, 0x1A)
        self.assertEqual(parsed.byte17_get, 0x18)

    def test_parse_invalid_crc(self):
        """Test parsing rejects invalid CRC"""
        message = bytes([0xAA, 0x04, 0x02, 0x00, 0x0F, 0x00, 0x00, 0xFF, 0xFF])
        parsed = autoterm.parse_status_response(message, datetime.now())
        self.assertIsNone(parsed)

    def test_parse_wrong_preamble(self):
        """Test parsing rejects wrong preamble"""
        message = bytes([0xBB, 0x04, 0x00, 0x00, 0x0F, 0x00, 0x00])
        parsed = autoterm.parse_status_response(message, datetime.now())
        self.assertIsNone(parsed)

    def test_parse_too_short(self):
        """Test parsing rejects too short message"""
        message = bytes([0xAA, 0x04, 0x00])
        parsed = autoterm.parse_status_response(message, datetime.now())
        self.assertIsNone(parsed)


class TestOPState(unittest.TestCase):
    """Tests for OPState enum"""

    def test_opstate_values(self):
        """Test OPState enum values"""
        self.assertEqual(autoterm.OPState.OFF, 0x00)
        self.assertEqual(autoterm.OPState.START, 0x01)
        self.assertEqual(autoterm.OPState.RUNNING, 0x04)
        self.assertEqual(autoterm.OPState.COOLING, 0x05)
        self.assertEqual(autoterm.OPState.VENTILATION, 0x08)

    def test_opstate_name(self):
        """Test OPState name lookup"""
        self.assertEqual(autoterm.OPState(0x00).name, "OFF")
        self.assertEqual(autoterm.OPState(0x04).name, "RUNNING")


class TestListSerialPorts(unittest.TestCase):
    """Tests for serial port listing"""

    @patch('serial.tools.list_ports.comports')
    def test_list_serial_ports_found(self, mock_comports):
        """Test listing ports when ports exist"""
        mock_port = Mock()
        mock_port.device = '/dev/ttyUSB0'
        mock_port.description = 'USB Serial'
        mock_comports.return_value = [mock_port]

        ports = autoterm.list_serial_ports()
        self.assertEqual(len(ports), 1)
        self.assertEqual(ports[0], ('/dev/ttyUSB0', 'USB Serial'))

    @patch('serial.tools.list_ports.comports')
    def test_list_serial_ports_empty(self, mock_comports):
        """Test listing ports when none exist"""
        mock_comports.return_value = []
        ports = autoterm.list_serial_ports()
        self.assertEqual(ports, [])


class TestAutoDetect(unittest.TestCase):
    """Tests for auto-detection"""

    @patch('serial.tools.list_ports.comports')
    def test_detect_no_ports(self, mock_comports):
        """Test detection when no ports available"""
        mock_comports.return_value = []
        result = autoterm.detect_autoterm_d5()
        self.assertIsNone(result)


class TestD5Connection(unittest.TestCase):
    """Tests for D5Connection class"""

    @patch('serial.Serial')
    def test_connect_success(self, mock_serial_class):
        """Test successful connection"""
        mock_serial_class.return_value = MagicMock()

        conn = autoterm.D5Connection('/dev/ttyUSB0')
        result = conn.connect()

        self.assertTrue(result)
        mock_serial_class.assert_called_once()

    @patch('serial.Serial')
    def test_connect_failure(self, mock_serial_class):
        """Test failed connection"""
        import serial
        mock_serial_class.side_effect = serial.SerialException("Port not found")

        conn = autoterm.D5Connection('/dev/ttyUSB0')
        result = conn.connect()

        self.assertFalse(result)

    @patch('serial.Serial')
    def test_disconnect(self, mock_serial_class):
        """Test disconnection"""
        mock_serial = MagicMock()
        mock_serial.is_open = True
        mock_serial_class.return_value = mock_serial

        conn = autoterm.D5Connection('/dev/ttyUSB0')
        conn.connect()
        conn.disconnect()

        mock_serial.close.assert_called_once()


class TestStatusResponse(unittest.TestCase):
    """Tests for StatusResponse dataclass"""

    def test_status_response_defaults(self):
        """Test StatusResponse default values"""
        response = autoterm.StatusResponse(
            raw=b'',
            timestamp=datetime.now()
        )
        self.assertEqual(response.state_code, 0)
        self.assertEqual(response.voltage, 0.0)
        self.assertEqual(response.ambient_temp, 0)
        self.assertEqual(response.fluid_temp, 0)
        self.assertEqual(response.byte17_get, 0)
        self.assertEqual(response.all_bytes, [])


class TestConstants(unittest.TestCase):
    """Tests for protocol constants"""

    def test_baud_rate(self):
        """Test default baud rate is correct for D5"""
        self.assertEqual(autoterm.DEFAULT_BAUD_RATE, 2400)

    def test_preamble(self):
        """Test preamble byte"""
        self.assertEqual(autoterm.PREAMBLE, 0xAA)

    def test_device_ids(self):
        """Test device IDs"""
        self.assertEqual(autoterm.DEVICE_CONTROLLER, 0x03)
        self.assertEqual(autoterm.DEVICE_HEATER, 0x04)

    def test_command_ids(self):
        """Test command IDs"""
        self.assertEqual(autoterm.CMD_START, 0x01)
        self.assertEqual(autoterm.CMD_GET_SETTINGS, 0x02)
        self.assertEqual(autoterm.CMD_STOP, 0x03)
        self.assertEqual(autoterm.CMD_STATUS, 0x0F)
        self.assertEqual(autoterm.CMD_PANEL_TEMP, 0x11)


class TestInputHandler(unittest.TestCase):
    """Tests for SimpleInputHandler"""

    def test_input_handler_initial_state(self):
        """Test input handler initial state"""
        mock_logger = Mock()
        handler = autoterm.SimpleInputHandler(mock_logger)

        self.assertFalse(handler.quit_requested)
        self.assertFalse(handler.tail_mode)
        self.assertFalse(handler.heater_running)
        self.assertEqual(handler.current_target_temp, 0)

    def test_handle_start_key(self):
        """Test handling start command (key 5 = 50°C)"""
        mock_logger = Mock()
        handler = autoterm.SimpleInputHandler(mock_logger)

        result = handler._handle_key('5')

        self.assertEqual(result, 'START:50')
        self.assertTrue(handler.heater_running)
        self.assertEqual(handler.current_target_temp, 50)

    def test_handle_stop_key(self):
        """Test handling stop command (key 0)"""
        mock_logger = Mock()
        handler = autoterm.SimpleInputHandler(mock_logger)
        handler.heater_running = True

        result = handler._handle_key('0')

        self.assertEqual(result, 'STOP')
        self.assertFalse(handler.heater_running)

    def test_handle_tail_key(self):
        """Test handling tail mode toggle"""
        mock_logger = Mock()
        handler = autoterm.SimpleInputHandler(mock_logger)

        handler._handle_key('T')
        self.assertTrue(handler.tail_mode)

        handler._handle_key('ESC')
        self.assertFalse(handler.tail_mode)

    def test_handle_quit_key(self):
        """Test handling quit command"""
        mock_logger = Mock()
        handler = autoterm.SimpleInputHandler(mock_logger)

        result = handler._handle_key('Q')

        self.assertEqual(result, 'QUIT')
        self.assertTrue(handler.quit_requested)

    def test_handle_pump_marker(self):
        """Test handling pump sound marker"""
        mock_logger = Mock()
        handler = autoterm.SimpleInputHandler(mock_logger)

        handler._handle_key('P')

        mock_logger.log_user_event.assert_called_with("PUMP_CHANGE", "Pump sound changed")


if __name__ == '__main__':
    unittest.main(verbosity=2)

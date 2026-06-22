import threading
import typing
from enum import IntEnum
import serial
import serial.rs485
import struct
import crcmod.predefined
import numpy as np
import time
from gpio_wrapper import ON_PI_5

try:
	import RPi.GPIO as GPIO
	on_rpi = True

	"""
	Trying to use the hardware serial port that is used from the RS485 CAN HAT, for that we need to enable the 
	hardware serial port by:
	
	sudo raspi-config
	Select Interfacing Options -> Serial, disable shell access, and enable the hardware serial port
	
	Then the serial port will be available at /dev/ttyS0	
	"""


except ImportError:
	on_rpi = False

	"""
	Trying to use the USB serial port that is used from the RS485 USB dongle
	It will be available at /dev/ttyACM0 or /dev/ttyUSB0 depending on the dongle
	"""

def print_info(text):
	print("DDSM115_INFO | {}".format(text))


def print_warning(text):
	print("DDSM115_WARNING | {}".format(text))


class DriveMode(IntEnum):
	CURRENT = 1
	VELOCITY = 2
	POSITION = 3

from dataclasses import dataclass


@dataclass
class MotorData:
	time_stamp: float  # in seconds
	id: int
	mode_value: int
	torque_current: int
	velocity: int
	position_deg: float  # in degrees
	error_code: int
	crc8: int


	@classmethod
	def from_bytes_generic_response(cls, data: bytearray) -> 'MotorData':
		if len(data) != 10:
			raise ValueError("Expected 10 bytes of data")

		id = data[0]
		mode_value = data[1]
		torque_current = (data[2] << 8) | data[3]
		velocity = (data[4] << 8) | data[5]
		position = (((data[6] << 8) | data[7]) / 32767 * 360) % 360 # Convert to degrees, 65536 is the full range of the encoder
		error_code = data[8]
		crc8 = data[9]

		return cls(
			time_stamp=time.time(),
			id=id,
			mode_value=mode_value,
			torque_current=torque_current,
			velocity=velocity,
			position_deg=position,
			error_code=error_code,
			crc8=crc8
		)

	@classmethod
	def from_bytes_get_feedback_command(cls, data: bytearray) -> 'MotorData':
		if len(data) != 10:
			raise ValueError("Expected 10 bytes of data")

		id = data[0]
		mode_value = data[1]
		torque_current = (data[2] << 8) | data[3]
		velocity = (data[4] << 8) | data[5]
		winding_temperature = data[6]
		position_deg = data[7] / 255 * 360
		error_code = data[8]
		crc8 = data[9]

		return cls(
			time_stamp=time.time(),
			id=id,
			mode_value=mode_value,
			torque_current=torque_current,
			velocity=velocity,
			position_deg=position_deg,
			error_code=error_code,
			crc8=crc8,
		)

	def __str__(self):
		return (f"MotorData(ID={self.id}, Mode={self.mode_value}, "
				f"TorqueCurrent={self.torque_current}, Velocity={self.velocity}, "
				f"PositionDeg={self.position_deg}, ErrorCode={self.error_code}, CRC8={self.crc8})")


class MotorControl:

	lock = threading.Lock()

	def __init__(self, device="/dev/ttyAMA0"):  # on cm4 when not disabling internal bluetooth device is /dev/ttyS0, but as soon as we have disable-bt overlay it also uses the AMA0 interface here
		try:
			self.ser = serial.rs485.RS485(device, 115200, timeout=0.1)
			self.ser.rs485_mode = serial.rs485.RS485Settings()
		except serial.serialutil.SerialException as e:
			print_warning(e)
			self.ser = None

		self.crc8 = crcmod.predefined.mkPredefinedCrcFun('crc-8-maxim')
		self.str_10bytes = ">BBBBBBBBBB"
		self.str_9bytes = ">BBBBBBBBB"

		self.__current_drive_mode: typing.Optional[DriveMode] = None

		threading.Thread(target=self.thread_establish_serial_connection, name="EstablishSerialConnectionThread").start()

	# def cb_serial_connection_established(self):
	# 	self.set_drive_mode(1, 3)

	def close(self):
		self.ser.close()

	def thread_establish_serial_connection(self):
		next_warning_print_time = time.time()
		while True:
			if self.ser is None:
				try:
					self.ser = serial.rs485.RS485("/dev/ttyAMA0" if ON_PI_5 else "/dev/ttyS0", 115200, timeout=0)
					self.ser.rs485_mode = serial.rs485.RS485Settings()

					self.connection_to_motor_established_callback()
				except serial.serialutil.SerialException as e:
					if time.time() >= next_warning_print_time:
						next_warning_print_time = time.time() + 60
						print_warning(e)
					self.ser = None
			time.sleep(1)

	######################
	### Math Functions ###
	######################
	def Int16ToBytesArray(self, data: int):
		byte1 = (data & 0xFF00) >> 8
		byte2 = (data & 0x00FF)
		return [byte1, byte2]

	def TwoBytesTo16Int(self, high_byte: int, lo_byte: int):
		int16 = ((high_byte & 0xFF)) << 8 | (lo_byte & 0xFF)
		return np.int16(int16).item()

	def map(self, val, in_min, in_max, out_min, out_max):
		return (val - in_min) * (out_max - out_min) / (in_max - in_min) + out_min

	def crc_attach(self, data_bytes: bytes):
		crc_int = self.crc8(data_bytes)
		data_bytesarray = bytearray(data_bytes)
		data_bytesarray.append(crc_int)
		full_cmd = bytes(data_bytesarray)
		
		return full_cmd

	def currentRawToCurrentAmp(self, cur_raw: int):
		return self.map(cur_raw, -32767, 32767, -8.0, 8.0)

	######################
	### Read/Write cmd ###
	######################
	def set_id(self, _id: int):
		"""
	 	connect only 1 motor, and call this function to set the ID of that motor
		"""

		input("Make sure only 1 motor is connected, press Enter to continue...")

		SET_ID = struct.pack(self.str_10bytes, 0xAA, 0x55, 0x53, _id, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00)
		for i in range(5):
			self.ser.write(SET_ID)

	def send_rpm(self, _id: int, rpm, acceleration_time=0):
		"""

		:param _id:
		:param acceleration_time: Unit is 0.1 ms per rpm. If set to 0, its also 0.1 ms, 10 e.g. is 1 ms, up to 255 is 25.5 ms
		:return:
		"""
		with MotorControl.lock:
			rpm = int(rpm)
			rpm_ints = self.Int16ToBytesArray(rpm)
			cmd_bytes = struct.pack(self.str_9bytes, _id, 0x64, rpm_ints[0], rpm_ints[1], 0x00, 0x00, acceleration_time, 0x00, 0x00)
			cmd_bytes = self.crc_attach(cmd_bytes)

			while not self.ser.writable():
				print_warning("send_rpm not writable")
				pass

			self.ser.write(cmd_bytes)
			return self._read_back_feedback_generic()

	def send_current(self, _id: int, current, acceleration_time=0):
		"""

		:param _id:
		:param acceleration_time: Unit is 0.1 ms per rpm. If set to 0, its also 0.1 ms, 10 e.g. is 1 ms, up to 255 is 25.5 ms
		:return:
		"""
		with MotorControl.lock:
			rpm = int(current)
			rpm_ints = self.Int16ToBytesArray(rpm)
			cmd_bytes = struct.pack(self.str_9bytes, _id, 0x64, rpm_ints[0], rpm_ints[1], 0x00, 0x00, acceleration_time, 0x00, 0x00)
			cmd_bytes = self.crc_attach(cmd_bytes)

			while not self.ser.writable():
				print_warning("send_rpm not writable")
				pass
			self.ser.write(cmd_bytes)

			return self._read_back_feedback_generic()


	def drive_motor_bytes(self, _id, drive_value, acceleration_time, brake=0):
		"""

		:parram _id: Motor ID
		:param drive_value: Depends on DriveMode, either velocity, current or position
		:param acceleration_time:
		:param brake: Only valid in DriveMode velocity
		:return: Bytes to send, without crc
		"""
		drive_value_bytes = self.Int16ToBytesArray(drive_value)
		cmd_bytes = struct.pack(self.str_9bytes, _id, 0x64, drive_value_bytes[0], drive_value_bytes[1], 0x00, 0x00, acceleration_time, brake, 0x00)
		cmd_bytes = self.crc_attach(cmd_bytes)
		return cmd_bytes


	def send_degree(self, _id: int, deg, acceleration_time=0):
		"""
		Args:
		- deg: in degrees

		Absolute angle position control.
		
		"""

		deg = deg % 360  # Ensure the degree is within 0-360 range

		with MotorControl.lock:
			# print("MAP", deg, int(self.map(deg, 0, 360, 0, 32767)))
			cmd_bytes = self.drive_motor_bytes(_id, int(self.map(deg, 0, 360, 0, 32767)), 10)
			cmd_bytes = self.crc_attach(cmd_bytes)
			self._clear_buffer()
			self.ser.write(cmd_bytes)
			feedback =  self._read_back_feedback_generic()
			# print(feedback)
			return feedback

	def set_brake(self, _id: int):
		with MotorControl.lock:
			try:
				cmd_bytes = self.drive_motor_bytes(_id, 0, 0, brake=0xFF)
				cmd_bytes = self.crc_attach(cmd_bytes)
				self._clear_buffer()
				self.ser.write(cmd_bytes)
				return self._read_back_feedback_generic()
			except AttributeError:
				print_warning("No serial connection")

	def set_drive_mode(self, _id: int, _mode: DriveMode):
		"""
		_mode: 0x01 current (torque), 0x02 velocity, 0x03 position
		"""

		with MotorControl.lock:
			print_info(f"Set {_id} as {_mode.name} mode")

			cmd_bytes = struct.pack(self.str_10bytes, _id, 0xA0, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, _mode)
			self._clear_buffer()
			self.ser.write(cmd_bytes)
			self.__current_drive_mode = _mode
			# return self._read_back_feedback_generic()

	def get_motor_id(self):
		with MotorControl.lock:
			command = struct.pack(self.str_10bytes, 0xC8, 0x64, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xDE)
			while not self.ser.writable():
				print_warning("get_motor_feedback not writable")
				pass
			self._clear_buffer()
			self.ser.write(command)
			return self._read_back_feedback_generic()

	def _clear_buffer(self):
		"""
		Must be called within lock is established, immediately after sending the command.
		:return:
		"""

		n = self.ser.read_all()
		if len(n) > 0:
			print_warning(f"clear buffer {len(n)} bytes")

	def _read_back_feedback_generic(self):
		"""
		Must be called within lock is established, immediately after sending the command.
		:return:
		"""

		read_bytes = self.ser.read(10)

		try:
			feedback_data = MotorData.from_bytes_generic_response(read_bytes)
			return feedback_data
		except ValueError:
			pass

		return None

	def get_motor_feedback(self, _id: int) -> typing.Optional[MotorData]:
		with MotorControl.lock:
			fb_req_cmd = struct.pack(self.str_9bytes, _id, 0x74, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00)
			fb_req_cmd = self.crc_attach(fb_req_cmd)
			while not self.ser.writable():
				print_warning("get_motor_feedback not writable")
				pass

			self._clear_buffer()
			self.ser.write(fb_req_cmd)
			read_bytes = self.ser.read(10)

			try:
				feedback_data = MotorData.from_bytes_get_feedback_command(read_bytes)
				return feedback_data
			except ValueError:
				pass
			return None

	def get_drive_mode(self):
		return self.__current_drive_mode

	def connection_to_motor_established_callback(self):
		# This method can be overridden to handle the event when the connection to the motor is established.
		pass

if __name__ == "__main__":
	import sys
	sys.path.append("/home/pi/Software/Source/")
 
	a = MotorControl()
	requested_new_id = 2
	a.set_id(requested_new_id)
	time.sleep(1)
	actual_new_id = a.get_motor_id()

	if actual_new_id == requested_new_id:
		print_info("ID set successfully")
	else:
		print_warning("Failed to set ID, actual ID is {}".format(actual_new_id))

	# a.send_rpm(1, 5)

	# a.set_drive_mode(1, 2)
	# a.send_rpm(1, 30)


	# while True:
	# 	a.get_motor_feedback(1)
	# 	time.sleep(0.1)

	# a.set_drive_mode(1, 3)
	# a.send_degree(1, 90)

	# a.get_motor_id()

	# a.set_id(2)
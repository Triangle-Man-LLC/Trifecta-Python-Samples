"""
    Driver for the Trifecta series of IMU/AHRS/INS devices
    Copyright 2026 4rge.ai and/or Triangle Man LLC
    Usage and redistribution of this code is permitted
    but this notice must be retained in all copies of the code.

    /// THIS SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED,
    /// INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE,
    /// AND NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM,
    /// DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
    /// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.

    This driver mirrors the protocol and packet layouts of the Trifecta-SDK
    (see Trifecta-SDK/include/FS_Trifecta_Defs_Packets.h and
    Trifecta-SDK/common/FS_Trifecta_Device_Utils.c).
"""
import base64
import serial
import math
import struct
from collections import deque

# Constants (mirroring FS_Trifecta_Defs_Platform_Types.h)
FS_MAX_DATA_LENGTH = 512  # Maximum serial read chunk in bytes
FS_MAX_PACKET_QUEUE_LENGTH = 16  # Maximum number of packets held in the queue
FS_MAX_PACKET_LENGTH = 256  # Maximum packet length in bytes
FS_MAX_CMD_LENGTH = 256  # Maximum command length in bytes
FS_MAX_CMD_QUEUE_LENGTH = 16  # Maximum number of commands in the queue

# Packet delimiters (mirroring FS_Trifecta_Defs_Communication.h)
FS_SERIAL_PACKET_HEADER = 0x3A  # ':' - start of a base64-encoded packet (legacy format)
FS_SERIAL_PACKET_HEADER_V2 = 0x40  # '@' - start of a binary packet
FS_SERIAL_PACKET_FOOTER = 0x21  # '!' - end of a packet
FS_SERIAL_COMMAND_TERMINATOR = 0x3B  # ';' - end of a command

# Command codes (mirroring fs_command_t)
FS_COMMAND_IDENTIFY = 0x49  # 'I'
FS_COMMAND_STREAM = 0x41  # 'A'
FS_COMMAND_RESTART = 0x52  # 'R'
FS_COMMAND_SET_YAW_DEG = 0x79  # 'y'

# Scaling constants (mirroring FS_Trifecta_Defs.h)
FS_GYRO_SCALER_DPS = 500
FS_ACCEL_SCALER_GS = 4
FS_INT16_MAX = 32767.0

# Packet type codes (mirroring fs_packet_type_t)
FS_PACKET_TYPE_IMU = 0  # C_PACKET_TYPE_IMU
FS_PACKET_TYPE_RESERVED = 3
FS_PACKET_TYPE_S_IMU = 4  # S_PACKET_TYPE_IMU (regular / simplified format)
FS_PACKET_TYPE_S_RESERVED = 7
FS_PACKET_TYPE_C2_IMU = 8  # C2_PACKET_TYPE_IMU (long format, Trifecta-M)
FS_PACKET_TYPE_C2_RESERVED = 11
FS_PACKET_TYPE_C64_IMU = 100  # Standard format with 64-bit UTC timestamp
FS_PACKET_TYPE_C64_RESERVED = 103
FS_PACKET_TYPE_S64_IMU = 104  # Simplified format with 64-bit UTC timestamp
FS_PACKET_TYPE_S64_RESERVED = 107
FS_PACKET_TYPE_C642_IMU = 108  # Long format with 64-bit UTC timestamp
FS_PACKET_TYPE_C642_RESERVED = 111

# Packed struct formats for each packet family (sizes verified against the
# FS_STATIC_ASSERT() size checks in FS_Trifecta_Defs_Packets.h).
_FS_PACKET_FORMATS = {
    # type, time(u32), 18 raw floats, q(4), mag(3), acc(3), omega(3), temp(3), status, diag, reserved(3), c, baro
    'composite': '<BIf' + 'f' * 30 + 'hhh' + 'bB3bbf',
    # type, time(u32), omega(3), q(4), mag(3), acc(3), reserved(3), temp(3), status, diag, reserved(3), c, baro
    'regular': '<BIf' + 'f' * 15 + 'hhh' + 'bB3bbf',
    # type, time(u32), 18 raw floats, q(4), mag(3), omega(3), acc(3), vel(3), pos(3 double), temp(3), status, diag, reserved(3), c, baro
    'composite2': '<BIf' + 'f' * 33 + '3d' + 'hhh' + 'bB3bbf',
    # Same as composite/regular/composite2 but with a 64-bit UTC timestamp.
    'composite64': '<BQf' + 'f' * 30 + 'hhh' + 'bB3bbf',
    'regular64': '<BQf' + 'f' * 15 + 'hhh' + 'bB3bbf',
    'composite64_2': '<BQf' + 'f' * 33 + '3d' + 'hhh' + 'bB3bbf',
}

_FS_PACKET_FAMILIES = [
    # (type_min, type_max, family_key, expected_size)
    (FS_PACKET_TYPE_IMU, FS_PACKET_TYPE_RESERVED, 'composite', 145),
    (FS_PACKET_TYPE_S_IMU, FS_PACKET_TYPE_S_RESERVED, 'regular', 85),
    (FS_PACKET_TYPE_C2_IMU, FS_PACKET_TYPE_C2_RESERVED, 'composite2', 181),
    (FS_PACKET_TYPE_C64_IMU, FS_PACKET_TYPE_C64_RESERVED, 'composite64', 149),
    (FS_PACKET_TYPE_S64_IMU, FS_PACKET_TYPE_S64_RESERVED, 'regular64', 89),
    (FS_PACKET_TYPE_C642_IMU, FS_PACKET_TYPE_C642_RESERVED, 'composite64_2', 185),
]


def obtain_packet_length(packet_type):
    """Mirrors obtain_packet_length() in FS_Trifecta_Device_Utils.c."""
    for type_min, type_max, family, size in _FS_PACKET_FAMILIES:
        if type_min <= packet_type <= type_max:
            return size
    return 0


def _packet_family(packet_type):
    for type_min, type_max, family, size in _FS_PACKET_FAMILIES:
        if type_min <= packet_type <= type_max:
            return family
    return None


# UART Configuration Constants
FS_TRIFECTA_SERIAL_BAUDRATE = 2000000
UART_DATA_BITS = 8
UART_PARITY = 'N'  # No parity
UART_STOP_BITS = 1
UART_FLOW_CONTROL = 0  # No hardware flow control


def fs_q_to_euler_angles(q0, q1, q2, q3, degrees=False):
    """Mirrors fs_q_to_euler_angles() in FS_Trifecta_Device.c. Returns (roll, pitch, yaw)."""
    estRoll = math.atan2(q0 * q1 + q2 * q3, 0.5 - q1 * q1 - q2 * q2)
    estPitch = math.asin(-2.0 * (q1 * q3 - q0 * q2))
    estYaw = math.atan2(q1 * q2 + q0 * q3, 0.5 - q2 * q2 - q3 * q3)

    if degrees:
        estRoll *= 180.0 / math.pi
        estPitch *= 180.0 / math.pi
        estYaw *= 180.0 / math.pi

    return estRoll, estPitch, estYaw


class FsPacket:
    """
    Mirrors the fs_packet_union_t union of FS_Trifecta_Defs_Packets.h.
    Fields available depend on the packet type:
      - All types:  type, time, q0-q3 (q0 = w), roll/pitch/yaw,
                    mag_x/y/z [mG], acc_x/y/z [m s^-2], omega_x/y/z [deg/s],
                    temperature (3 x int16), device_motion_status, diagnostic_flag,
                    barometric_pressure [mbar]
      - composite / composite2: raw per-sensor fields ax0..gz2
      - composite2 / composite64_2 only: vx/vy/vz [m s^-1], rx/ry/rz (lat [deg], long [deg], height [m])
    """

    def __init__(self):
        self.type = 0
        self.time = 0

        # Raw, per-sensor measurements (composite types only)
        self.ax0 = self.ay0 = self.az0 = 0.0
        self.gx0 = self.gy0 = self.gz0 = 0.0
        self.ax1 = self.ay1 = self.az1 = 0.0
        self.gx1 = self.gy1 = self.gz1 = 0.0
        self.ax2 = self.ay2 = self.az2 = 0.0
        self.gx2 = self.gy2 = self.gz2 = 0.0

        # Orientation
        self.q0 = self.q1 = self.q2 = self.q3 = 0.0
        self.roll = self.pitch = self.yaw = 0.0

        # Compensated measurements (physical units, taken as-is from the packet)
        self.mag_x = self.mag_y = self.mag_z = 0.0  # Magnetometer [mG]
        self.acc_x = self.acc_y = self.acc_z = 0.0  # Acceleration [m s^-2]
        self.omega_x = self.omega_y = self.omega_z = 0.0  # Angular velocity [deg/s]

        # Velocity / position (composite2 types only, Trifecta-M)
        self.vx = self.vy = self.vz = 0.0
        self.rx = self.ry = self.rz = 0.0

        # Status fields
        self.temperature = (0, 0, 0)  # Raw int16 sensor temperatures
        self.device_motion_status = 0  # == 1 if stationary, 2 if in motion, 0 if unknown
        self.diagnostic_flag = 0  # Bitmask of fs_device_diagnostic_flags_t
        self.barometric_pressure = 0.0  # [mbar]

    def update_from_data(self, data):
        """Parse a raw (already base64-decoded or binary) packet blob."""
        family = _packet_family(data[0])
        if family is None:
            return -1
        fmt = _FS_PACKET_FORMATS[family]
        expected = struct.calcsize(fmt)
        if len(data) < expected:
            return -1

        fields = struct.unpack(fmt, data[:expected])
        (self.type, self.time) = (fields[0], fields[1])

        if family in ('composite', 'composite64'):
            (self.ax0, self.ay0, self.az0, self.gx0, self.gy0, self.gz0,
             self.ax1, self.ay1, self.az1, self.gx1, self.gy1, self.gz1,
             self.ax2, self.ay2, self.az2, self.gx2, self.gy2, self.gz2,
             self.q0, self.q1, self.q2, self.q3,
             self.mag_x, self.mag_y, self.mag_z,
             self.acc_x, self.acc_y, self.acc_z,
             self.omega_x, self.omega_y, self.omega_z,
             t0, t1, t2,
             self.device_motion_status, self.diagnostic_flag,
             _r0, _r1, _r2, _c,
             self.barometric_pressure) = fields[2:]
        elif family in ('regular', 'regular64'):
            (self.omega_x, self.omega_y, self.omega_z,
             self.q0, self.q1, self.q2, self.q3,
             self.mag_x, self.mag_y, self.mag_z,
             self.acc_x, self.acc_y, self.acc_z,
             _r0, _r1, _r2,
             t0, t1, t2,
             self.device_motion_status, self.diagnostic_flag,
             _r3, _r4, _r5, _c,
             self.barometric_pressure) = fields[2:]
        else:  # composite2 / composite64_2
            (self.ax0, self.ay0, self.az0, self.gx0, self.gy0, self.gz0,
             self.ax1, self.ay1, self.az1, self.gx1, self.gy1, self.gz1,
             self.ax2, self.ay2, self.az2, self.gx2, self.gy2, self.gz2,
             self.q0, self.q1, self.q2, self.q3,
             self.mag_x, self.mag_y, self.mag_z,
             self.omega_x, self.omega_y, self.omega_z,
             self.acc_x, self.acc_y, self.acc_z,
             self.vx, self.vy, self.vz,
             self.rx, self.ry, self.rz,
             t0, t1, t2,
             self.device_motion_status, self.diagnostic_flag,
             _r0, _r1, _r2, _c,
             self.barometric_pressure) = fields[2:]

        self.temperature = (t0, t1, t2)
        self.roll, self.pitch, self.yaw = fs_q_to_euler_angles(
            self.q0, self.q1, self.q2, self.q3, degrees=True)
        return 0

    def raw_angular_velocity(self):
        """Mirrors fs_angular_velocity_raw_from_packet(): averaged raw gyro scaled to deg/s.
        Returns None for regular (simplified) packets which carry no raw gyro fields."""
        if _packet_family(self.type) in ('regular', 'regular64'):
            return None
        scale = FS_GYRO_SCALER_DPS / (3.0 * FS_INT16_MAX)
        return ((self.gx0 + self.gx1 + self.gx2) * scale,
                (self.gy0 + self.gy1 + self.gy2) * scale,
                (self.gz0 + self.gz1 + self.gz2) * scale)

    def raw_acceleration(self):
        """Mirrors fs_acceleration_raw_from_packet(): averaged raw accel scaled to m/s^2.
        Returns None for regular (simplified) packets which carry no raw accel fields."""
        if _packet_family(self.type) in ('regular', 'regular64'):
            return None
        scale = FS_ACCEL_SCALER_GS / (3.0 * FS_INT16_MAX)
        return ((self.ax0 + self.ax1 + self.ax2) * scale,
                (self.ay0 + self.ay1 + self.ay2) * scale,
                (self.az0 + self.az1 + self.az2) * scale)


class FsDevice:
    def __init__(self, port):
        """
        Starts device communication over UART at 2 Mbaud.
        :param port: Serial port name (e.g., '/dev/ttyUSB0' or 'COM3')
        """
        self.uart = serial.Serial(
            port=port,
            baudrate=FS_TRIFECTA_SERIAL_BAUDRATE,
            bytesize=UART_DATA_BITS,
            parity=UART_PARITY,
            stopbits=UART_STOP_BITS,
            timeout=0.004,  # 4 ms timeout
            write_timeout=0.004,
            xsflow_on=UART_FLOW_CONTROL,
        )
        print(f"UART initialized on port: {port} Baudrate: {FS_TRIFECTA_SERIAL_BAUDRATE}")
        self.name = "Unknown"
        self.packet = FsPacket()  # Last received packet
        self.packet_queue = deque(maxlen=FS_MAX_PACKET_QUEUE_LENGTH)
        self.data_buffer = bytearray()  # Leftover partial data between reads
        self.command_queue = []

    def _fs_send_command(self, cmd_str):
        """Sends a raw command string (without the leading ';') over UART."""
        command = bytearray((';' + cmd_str + ';').encode('ascii'))
        try:
            self.uart.write(command)
        except serial.serialutil.SerialTimeoutException:
            print(f'Timeout on {self.uart.port}, trying again later!')
        except Exception as e:
            print(f'Failed to write to {self.uart.port}: {e}')

    def fs_identify_device(self):
        """
        Mirrors the identification handshake of fs_serial_start():
        sends ";A0;I0;I0;" and waits for the identify response command.
        Return: True if device detected.
        """
        command = bytearray(b';A0;I0;I0;')
        try:
            self.uart.write(command)
        except Exception as e:
            print(f'Failed to write to {self.uart.port}: {e}')
            return False
        response = self.uart.read(FS_MAX_DATA_LENGTH)
        if not response:
            return False
        if self.fs_device_parse_packet(response) != 0:
            return False
        return self.name != "Unknown"

    def fs_set_stream_state(self, do_stream):
        """Mirrors fs_start_stream()/fs_stop_stream(): sends ";A1;" or ";A0;"."""
        self._fs_send_command('%c%d' % (chr(FS_COMMAND_STREAM), 1 if do_stream else 0))

    def fs_read_oneshot(self):
        """Mirrors fs_read_one_shot(): sends ";A2;" and handles the resulting packet."""
        self._fs_send_command('%c%d' % (chr(FS_COMMAND_STREAM), 2))
        self.fs_handle_receive_buffer()

    def fs_set_heading(self, heading_deg):
        """Mirrors fs_set_ahrs_heading(): sends ";y<DEG>;" (degrees)."""
        self._fs_send_command('%c%.8f' % (chr(FS_COMMAND_SET_YAW_DEG), heading_deg))

    def fs_restart_device(self):
        """Mirrors fs_serial_device_restart(): sends ";R0;"."""
        self._fs_send_command('%c%d' % (chr(FS_COMMAND_RESTART), 0))

    def fs_handle_receive_buffer(self):
        """Reads whatever is available from UART and parses it."""
        try:
            response = self.uart.read(FS_MAX_DATA_LENGTH)
            if response:
                self.fs_device_parse_packet(response)
        except serial.serialutil.SerialTimeoutException:
            print(f'Timeout on {self.uart.port}, trying again later!')
        except Exception as e:
            print(f'Failed to read on {self.uart.port}: {e}')

    def fs_log_output(self, message, *args):
        """Alias for print()"""
        print(message % args)

    def fs_enqueue_into_command_queue(self, cmd_str):
        if len(self.command_queue) >= FS_MAX_CMD_QUEUE_LENGTH:
            self.fs_log_output("[Trifecta] Device command queue was full!")
            return -1
        self.command_queue.append(cmd_str)
        return 0

    def fs_handle_received_commands(self, cmd_buf):
        """Mirrors fs_handle_received_commands() in FS_Trifecta_Device.c.
        Accepts one command segment (already split at ';' terminators)."""
        if isinstance(cmd_buf, (bytes, bytearray)):
            cmd_buf = cmd_buf.decode('ascii', 'ignore')
        cmd = cmd_buf.strip('\x00')
        if len(cmd) == 0:
            return 0
        cmd_char = cmd[0]
        params = cmd[1:]
        if cmd_char == chr(FS_COMMAND_IDENTIFY):
            self.name = params
        # Additional identify parameters ('p' serial number, 'm' model, 'f' firmware
        # version, 'd' description, 'b' baudrate, 's'/'1' SSIDs) are logged for
        # convenience, mirroring the C driver's handling of fs_command_t.
        elif cmd_char in ('p', 'm', 'f', 'd', 'b', 's', '1', 't'):
            print(f"[Trifecta] Device parameter '{cmd_char}': {params}")
        return 0

    def fs_update_most_recent_packet(self, decoded):
        """Mirrors fs_enqueue_into_packet_queue(): store the packet and update state."""
        packet_length = obtain_packet_length(decoded[0])
        if packet_length <= 0:
            self.fs_log_output("[Trifecta] Rejected invalid packet type: %d!", decoded[0])
            return -1
        if len(decoded) < packet_length:
            self.fs_log_output("[Trifecta] Truncated packet: got %d bytes, expected %d!",
                               len(decoded), packet_length)
            return -1
        # Copy the packet into a new object (the SDK copies packets into its
        # ringbuffer; storing a reference would alias every queue entry).
        packet = FsPacket()
        if packet.update_from_data(decoded) != 0:
            return -1
        self.packet = packet
        # Push onto the queue (oldest elements are overwritten on overflow, matching
        # the FORCE-push behavior of the SDK's packet ringbuffer).
        self.packet_queue.append(packet)
        return 0

    def fs_segment_packets(self, rx_buf):
        """Mirrors segment_packets() in FS_Trifecta_Device_Utils.c for binary packets."""
        pos = 0
        packet_count = 0
        while pos < len(rx_buf):
            packet_type = rx_buf[pos]
            packet_length = obtain_packet_length(packet_type)
            if packet_length == 0:
                self.fs_log_output("[Trifecta] Non-binary packet detected in binary stream!")
                return -1
            if pos + packet_length > len(rx_buf):
                # Partial packet at end of buffer - wait for more bytes.
                return -1
            if self.fs_update_most_recent_packet(rx_buf[pos:pos + packet_length]) != 0:
                return -1
            packet_count += 1
            pos += packet_length
        return packet_count

    def fs_device_parse_packet(self, rx_buf):
        """Mirrors fs_device_process_packets_serial(): buffers partial data and
        extracts base64 packets (':...!'), binary packets ('@...!') and commands ('...;')."""
        self.data_buffer += rx_buf
        data = self.data_buffer
        while len(data) > 0:
            exclam_index = data.find(FS_SERIAL_PACKET_FOOTER)
            colon_index = data.find(FS_SERIAL_PACKET_HEADER)
            binary_index = data.find(FS_SERIAL_PACKET_HEADER_V2)
            semicolon_index = data.find(FS_SERIAL_COMMAND_TERMINATOR)

            if (exclam_index != -1 and colon_index != -1 and colon_index < exclam_index
                    and (binary_index == -1 or colon_index < binary_index)
                    and (semicolon_index == -1 or colon_index < semicolon_index)):
                # Base64 packet between ':' and '!'
                payload = bytes(data[colon_index + 1:exclam_index])
                try:
                    decoded = base64.b64decode(payload, validate=False)
                except Exception:
                    decoded = b''
                if len(decoded) == 0 or self.fs_update_most_recent_packet(decoded) != 0:
                    self.fs_log_output("[Trifecta] Failed to decode Base64 packet!")
                del data[:exclam_index + 1]
            elif (binary_index != -1
                    and (colon_index == -1 or binary_index < colon_index)
                    and (semicolon_index == -1 or binary_index < semicolon_index)):
                # Binary packet after '@'. Note that the payload is raw data and
                # may itself contain delimiter bytes, so the frame is consumed
                # based on the packet length derived from the type byte rather
                # than by scanning for the '!' footer.
                pos = binary_index + 1
                if pos >= len(data):
                    break
                packet_length = obtain_packet_length(data[pos])
                if packet_length <= 0:
                    # Unknown packet type - drop up to the next '!' if available.
                    if exclam_index == -1:
                        break
                    del data[:exclam_index + 1]
                    continue
                if pos + packet_length > len(data):
                    # Partial packet - wait for more data.
                    break
                if self.fs_segment_packets(data[pos:pos + packet_length]) < 0:
                    break
                pos += packet_length
                # Consume the '!' footer if present.
                if pos < len(data) and data[pos] == FS_SERIAL_PACKET_FOOTER:
                    pos += 1
                del data[:pos]
            elif semicolon_index != -1:
                # Command segment ending at ';' (skip empty segments from leading ';')
                segment = data[:semicolon_index]
                if len(segment) > 0:
                    self.fs_handle_received_commands(segment)
                del data[:semicolon_index + 1]
            elif data[0] == FS_SERIAL_PACKET_FOOTER:
                # Stray footer byte (e.g. corrupted frame) - discard it.
                del data[:1]
            else:
                # No complete segment found - keep leftovers for the next read.
                break
        if len(data) > 4 * FS_MAX_DATA_LENGTH:
            # Stream is hopelessly out of sync or corrupted; drop everything.
            self.fs_log_output("[Trifecta] RX buffer overflowed while out of sync, discarding!")
            del data[:]
        return 0
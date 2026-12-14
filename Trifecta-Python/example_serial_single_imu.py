"""
    In this example, data from the Trifecta device is sent over serial.
    The code in this file is released into the public domain.
    
    /// THIS SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED,
    /// INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE,
    /// AND NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM,
    /// DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
    /// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
"""
import serial  # Import the pyserial module for UART.
import serial.tools.list_ports
import time

from fs_trifecta import FsDevice

# List all available ports.
ports = serial.tools.list_ports.comports()
available_ports = [port.device for port in ports]

initialized = False
imu = None

# Try initializing each port until successful.
for port in available_ports:
    try:
        imu = FsDevice(port=port)
        for i in range(0,5):
            print(f'Trying connection on {port}...')
            initialized = (imu.fs_identify_device() == True)
            time.sleep(0.1)
        
            if(initialized):
                print(f'Successfully connected on {port}!')
                print(f'Device name: {imu.name}')
                imu.fs_set_stream_state(True) # Start streaming.
                break  # Exit the loop once successful.
        if(initialized):
            break # Exit the second loop as well, we only are reading from one IMU only
    except Exception as e:
        print(f'Failed to initialize on {port}: {e}')

if not initialized:
    print('All attempts to initialize the device have failed.')
    raise SystemExit(1)

# Then, enter a main loop which reads IMU data.
counter = 0
try:
    while True:
        imu.fs_handle_receive_buffer()
        packet = imu.packet
        print(f'IMU Data - Time: {packet.time}, Type: {packet.type}, '
              f'Quaternion: ({packet.q0},{packet.q1},{packet.q2},{packet.q3}), '
              f'Euler: ({packet.roll:.2f}, {packet.pitch:.2f}, {packet.yaw:.2f}), '
              f'Omega (deg/s): ({packet.omega_x:.2f}, {packet.omega_y:.2f}, {packet.omega_z:.2f}), '
              f'Acc (m/s^2): ({packet.acc_x:.2f}, {packet.acc_y:.2f}, {packet.acc_z:.2f}), '
              f'Baro (mbar): {packet.barometric_pressure:.2f}\r')
        if (counter % 1000 == 0):
            imu.fs_set_stream_state(True) # [Optional] Send a keepalive signal in case the IMU cable was unplugged etc.
        counter+=1
        # Handle your other tasks here e.g. read from other sensors, GPIO, etc.

        # [Optional] Small delay to prevent CPU overload (adjust as needed).
        time.sleep(0.001)
except KeyboardInterrupt:
    # Cleanup on shutdown received.
    imu.fs_set_stream_state(False)
    time.sleep(0.1)
    print("\nIMU stream stopped. Exiting!")
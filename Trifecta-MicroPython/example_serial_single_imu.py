"""
    In this example, data from the Trifecta IMU device is received over serial.
    The code in this file is released into the public domain.
    
    /// THIS SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED,
    /// INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE,
    /// AND NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM,
    /// DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
    /// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
"""

import time
from fs_trifecta_mp import FsDevice

# For micropython, it is good to wait for a bit before starting to avoid soft-bricking your device by accident,
# that way you can CTRL + C out of it.
time.sleep(2) 

# Create a new device handle(self, uart_id, tx_pin, rx_pin).
# Set the tx_pin and rx_pin to the actual pins on your device.
imu = FsDevice(uart_id = 1, tx_pin = 18, rx_pin = 26)

# While FsDevice.fs_identify_device() is false, wait 100 ms and call the function again.
initialized = False
while(not initialized):
    print('Waiting for IMU connection!')
    initialized = imu.fs_identify_device()
    time.sleep(0.05)
    if(initialized):
        print('Successfully connected on to IMU!')
        print('Device name:', imu.name)
        imu.fs_set_stream_state(True) # Start streaming
        break  # Exit the loop once successful

# Then, enter a main loop which reads IMU data.
counter = 0
while(True):
    imu.fs_handle_receive_buffer()
    packet = imu.packet
    print('IMU Data - Time: {}, Type: {}, Quaternion: ({},{},{},{}), Euler: ({:.2f}, {:.2f}, {:.2f}), Omega (deg/s): ({:.2f}, {:.2f}, {:.2f}), Acc (m/s^2): ({:.2f}, {:.2f}, {:.2f}), Baro (mbar): {:.2f}'.format(
        packet.time, packet.type,
        packet.q0, packet.q1, packet.q2, packet.q3,
        packet.roll, packet.pitch, packet.yaw,
        packet.omega_x, packet.omega_y, packet.omega_z,
        packet.acc_x, packet.acc_y, packet.acc_z,
        packet.barometric_pressure))
    if (counter % 1000 == 0):
        imu.fs_set_stream_state(True) # [Optional] Send a keepalive signal in case the IMU cable was unplugged etc.
    counter+=1
    # Handle your other tasks here e.g. read from other sensors, GPIO, etc.

    time.sleep(0.001) # Sleep for 1 ms to prevent CPU overloading.
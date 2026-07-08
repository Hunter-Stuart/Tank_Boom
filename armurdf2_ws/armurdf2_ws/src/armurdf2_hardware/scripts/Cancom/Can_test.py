import Can_com
from time import sleep

Can_Device = Can_com.Can_Device()
Can_Device.open_device()
Can_Device.start_device()

data=[0x00,0x00,0x00,0x3F]
id=0x201
Can_Device.start_receive()
Can_Device.data_transmit(frame_id=id,data=data)

# while 1:
#     Can_Device.data_transmit(frame_id=id,data=data)
#     sleep(1)
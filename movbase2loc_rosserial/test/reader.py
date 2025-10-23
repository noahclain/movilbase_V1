import serial, threading, time

ser = serial.Serial('/dev/pts/4', 115200)


topic_response = """
    ff fe 59 00 a6 00 00 66 00 11 00 00 00 2f 73 65
    6e 73 6f 72 73 2f 65 6e 63 6f 64 65 72 73 16 00
    00 00 70 6c 61 74 61 66 6f 72 6d 61 5f 6d 73 67
    73 2f 57 68 65 65 6c 73 20 00 00 00 36 34 31 65
    61 35 34 38 39 63 66 36 62 31 66 66 65 30 32 33
    31 61 38 31 61 64 65 66 30 30 62 33 00 01 00 00
    a9
    ff fe 59 00 a6 00 00 67 00 11 00 00 00 2f 73 65
    6e 73 6f 72 73 2f 63 75 72 72 65 6e 74 73 16 00
    00 00 70 6c 61 74 61 66 6f 72 6d 61 5f 6d 73 67
    73 2f 57 68 65 65 6c 73 20 00 00 00 36 34 31 65
    61 35 34 38 39 63 66 36 62 31 66 66 65 30 32 33
    31 61 38 31 61 64 65 66 30 30 62 33 00 01 00 00
    85
    ff fe 54 00 ab 00 00 68 00 13 00 00 00 2f 4c 61
    75 6e 63 68 70 61 64 2f 72 65 73 70 6f 6e 73 65
    0f 00 00 00 73 74 64 5f 6d 73 67 73 2f 55 49 6e
    74 31 36 20 00 00 00 31 64 66 37 39 65 64 66 32
    30 38 62 36 32 39 66 65 36 62 38 31 39 32 33 61
    35 34 34 35 35 32 64 00 01 00 00 de
    ff fe 5b 00 a4 01 00 64 00 13 00 00 00 2f 72 65
    66 65 72 65 6e 63 65 73 2f 74 6f 72 71 75 65 73
    16 00 00 00 70 6c 61 74 61 66 6f 72 6d 61 5f 6d
    73 67 73 2f 57 68 65 65 6c 73 20 00 00 00 36 34
    31 65 61 35 34 38 39 63 66 36 62 31 66 66 65 30
    32 33 31 61 38 31 61 64 65 66 30 30 62 33 00 01
    00 00 d3
    ff fe 53 00 ac 01 00  65 00 12 00 00 00 2f 4c
    61 75 6e 63 68 70 61 64  2f 63 6f 6d 6d 61 6e 64
    0f 00 00 00 73 74 64 5f  6d 73 67 73 2f 55 49 6e
    74 31 36 20 00 00 00 31  64 66 37 39 65 64 66 32
    30 38 62 36 32 39 66 65  36 62 38 31 39 32 33 61
    35 34 34 35 35 32 64 00  01 00 00 71
"""


topic_hex = bytes.fromhex(topic_response.replace(' ', '').replace('\n', ''))

query = b'\xff\xfe\x00\x00\xff\x00\x00\xff'

def references():
    while True:
        time.sleep(5)
        print('sending references')
        ref_str = 'ff fe 0c 00 f3 66 00 00 00 00 40 00 00 80 3f 00 00 40 40 1a'
        ref_byte = bytes.fromhex(ref_str.replace(' ', '').replace('\n', ''))
        ser.write(ref_byte)
        ref_str = 'ff fe 0c 00 f3 67 00 00 00 00 00 00 00 00 00 00 00 00 00 98'
        ref_byte = bytes.fromhex(ref_str.replace(' ', '').replace('\n', ''))
        ser.write(ref_byte)



hex_str = 'ff fe 08 00 f7 0a 00 00  00 00 00 00 00 00 00 f5'
time_sync = bytes.fromhex(hex_str.replace(' ', '').replace('\n', ''))

log_str = 'fffe1600e90700011100000048656c6c6f2066726f6d206465766963658e' 
log_msg = bytes.fromhex(log_str)

def sender():
    while True:
        print("Requesting time")
        ser.write(time_sync)
        time.sleep(5)
        print("Seding log")
        ser.write(log_msg)
        time.sleep(5)


threading.Thread(target=sender, daemon=True).start()

def tryRead(length):
    try:
        bytes_remaining = length
        result = bytearray()
        while bytes_remaining != 0: 
            received = ser.read(bytes_remaining)
            if len(received) != 0:
                result.extend(received)
                bytes_remaining -= len(received)

        if bytes_remaining != 0:
            raise IOError("Returned short (expected %d bytes, received %d instead)." % (length, length - bytes_remaining))

        return bytes(result)
    except Exception as e:
        raise IOError("Serial Port read failure: %s" % e)

references_flag = False

while True:
    data = tryRead(8)
    if data == query:
        ser.write(topic_hex)
        if not references_flag:
            references_flag = True
            threading.Thread(target=references, daemon=True).start()
    if data[:6] == b'\xff\xfe\x08\x00\xf7\n':
        tryRead(8)
        print("Llego time")
    else:
        print("Llego data rara")
        print(data)
    # if data:
    #     ser.write(data)

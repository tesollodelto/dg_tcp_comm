"""Mock TCP regression: extended/fragmented info must not contaminate data frames."""
import socket,subprocess,sys,threading,time
probe=sys.argv[1]
# Firmware 4: 12 motors and 3 fingertips, the 7th motor with another version. Then all entries blank.
kinds=[(0x0501,0x0203,0x01)]*6+[(0x0502,0x0203,0x01)]+[(0x0501,0x0203,0x01)]*5+[(0x0304,0x0106,0x21)]*3+[(0,0,0)]*10
modules=b''.join(k[0].to_bytes(2,'big') for k in kinds)+b''.join(k[1].to_bytes(2,'big') for k in kinds)+bytes(k[2] for k in kinds)
listed=['  Modules:          1-6: app 5.1, boot 2.3, type 0x1','                    7: app 5.2, boot 2.3, type 0x1',
        '                    8-12: app 5.1, boot 2.3, type 0x1','                    13-15: app 3.4, boot 1.6, type 0x21']
blank=['  Modules:          not listed by the gripper']
for size,cmd,success,table,lines in [(7,8,True,b'',[]),(9,8,True,b'',[]),(136,8,True,modules,listed),(136,8,True,b'',blank),
                                     (137,8,True,modules,[]),(0,8,False,b'',[]),(1025,8,False,b'',[]),(136,1,False,b'',[])]:
    errors=[]
    with socket.socket() as server:
        server.bind(('127.0.0.1',0));server.listen(1);server.settimeout(5)
        def serve():
            try:
                with server.accept()[0] as client:
                    client.settimeout(5)
                    def recv(n):
                        data=b''
                        while len(data)<n:
                            chunk=client.recv(n-len(data))
                            if not chunk:raise RuntimeError('closed')
                            data+=chunk
                        return data
                    assert recv(3)==bytes.fromhex('00 03 08')
                    frame=size.to_bytes(2,'big')
                    if 7<=size<=1024:frame+=(bytes([cmd,0x3f,2,4,0])+(bytes(4)+table if table else b'')).ljust(size-2,b'\0')
                    client.sendall(frame[:2]);time.sleep(.005);client.sendall(frame[2:])
                    if success:
                        for _ in range(2):
                            n=int.from_bytes(recv(2),'big');assert recv(n-2)==bytes.fromhex('01 01 02 03 04 07')
                            body=b''.join(bytes([i+1])+int(600).to_bytes(2,'big',signed=True)+bytes(5) for i in range(12))+bytes(20)
                            response=(len(body)+3).to_bytes(2,'big')+bytes([1])+body
                            client.sendall(response)
            except Exception as e:errors.append(e)
        worker=threading.Thread(target=serve);worker.start()
        result=subprocess.run([probe,'127.0.0.1',str(server.getsockname()[1]),'2'],capture_output=True,text=True,timeout=10)
        worker.join(6)
        assert not worker.is_alive() and not errors,errors
        assert (result.returncode==0)==success,(size,result.stdout,result.stderr)
        if success:assert 'joint_degrees=60 60' in result.stdout,result.stdout
        shown=[l for l in result.stdout.splitlines() if 'Modules:' in l or ': app ' in l]
        assert shown==lines,(size,shown)
print('Version framing regression passed (7/9/136 bytes, module list, fragments, invalid length/command, following data frames).')

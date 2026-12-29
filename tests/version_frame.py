"""Mock TCP regression: extended/fragmented info must not contaminate data frames."""
import socket,subprocess,sys,threading,time
probe=sys.argv[1]
for size,cmd,success in [(7,8,True),(9,8,True),(136,8,True),(0,8,False),(1025,8,False),(136,1,False)]:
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
                    if 7<=size<=1024:frame+=bytes([cmd,0x3f,2,4,0])+bytes(size-7)
                    client.sendall(frame[:2]);time.sleep(.005);client.sendall(frame[2:])
                    if success:
                        for _ in range(2):
                            n=int.from_bytes(recv(2),'big');assert recv(n-2)==bytes.fromhex('01 01 02 03 04 07')
                            body=b''.join(bytes([i+1])+int(6000).to_bytes(2,'big',signed=True)+bytes(5) for i in range(12))+bytes(20)
                            response=(len(body)+3).to_bytes(2,'big')+bytes([1])+body
                            client.sendall(response)
            except Exception as e:errors.append(e)
        worker=threading.Thread(target=serve);worker.start()
        result=subprocess.run([probe,'127.0.0.1',str(server.getsockname()[1]),'2'],capture_output=True,text=True,timeout=10)
        worker.join(6)
        assert not worker.is_alive() and not errors,errors
        assert (result.returncode==0)==success,(size,result.stdout,result.stderr)
        if success:assert 'joint_degrees=60 60' in result.stdout,result.stdout
print('Version framing regression passed (7/9/136 bytes, fragments, invalid length/command, following data frames).')

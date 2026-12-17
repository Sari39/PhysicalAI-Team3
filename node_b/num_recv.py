import socket

CHANNEL = 4


def main():
    server = socket.socket(socket.AF_BLUETOOTH, socket.SOCK_STREAM, socket.BTPROTO_RFCOMM)
    server.bind((socket.BDADDR_ANY, CHANNEL))
    server.listen(1)
    print(f"[대기 중] RFCOMM 채널 {CHANNEL}번에서 숫자 수신 대기...")

    try:
        while True:
            conn, addr = server.accept()
            print(f"[연결됨] {addr}")
            try:
                data = conn.recv(1024)
                if data:
                    text = data.decode("utf-8", errors="replace").strip()
                    print(f"[받은 숫자/데이터] {text}")
                    conn.sendall(f"ACK:{text}".encode("utf-8"))
            finally:
                conn.close()
    except KeyboardInterrupt:
        print("\n[종료]")
    finally:
        server.close()


if __name__ == "__main__":
    main()
def send_image_via_udp(self, frame, ip, port):
        """通过 UDP 发送图片数据（压缩为 JPEG 以减小大小）"""
        def connect_and_send():
            try:
                # 压缩图片为 JPEG
                encode_param = [int(cv2.IMWRITE_JPEG_QUALITY), 100]  # 质量 90%
                result, encimg = cv2.imencode('.jpg', frame, encode_param)
                if not result:
                    self.get_logger().error('图片编码失败')
                    return
                
                # 获取图片数据
                img_data = encimg.tobytes()
                
                # 如果图片太大，分包发送（UDP MTU 通常 1500 字节）
                chunk_size = 1400  # 留出空间给头部
                chunks = [img_data[i:i+chunk_size] for i in range(0, len(img_data), chunk_size)]
                
                udp_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                
                # 发送包数量
                header = f"{len(chunks)}".encode('utf-8')
                udp_socket.sendto(header, (ip, port))
                
                # 发送每个包
                for i, chunk in enumerate(chunks):
                    packet = f"{i}:{len(chunk)}:".encode('utf-8') + chunk
                    udp_socket.sendto(packet, (ip, port))
                
                udp_socket.close()

                self.get_logger().info(f'已发送{len(chunks)} 个包到 {ip}:{port}')

            except Exception as e:
                self.get_logger().error(f'UDP 发送图片出错: {e}')

        # 创建并启动线程发送图片
        thread = threading.Thread(target=connect_and_send)
        thread.start()
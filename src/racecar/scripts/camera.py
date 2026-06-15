import cv2
#指定摄像头的ID，0表示默认的摄像头，1表示第二个摄像头，依此类推
cap = cv2.VideoCapture(0)

while True:
    ret, frame = cap.read()
    if not ret:
        break  # 如果读取帧失败，退出循环
    cv2.imshow('frame', frame)
    if cv2.waitKey(1) & 0xFF == ord('q'):
        break
# 循环结束后释放资源并关闭窗口
cap.release()
cv2.destroyAllWindows()
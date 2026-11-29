"""코카콜라 캔 YOLO26n 학습 (Orin GPU). 실행: cd ~/yolo && nohup python3 train_coke.py > train_coke.log 2>&1 &"""
from ultralytics import YOLO

model = YOLO('/home/orin/yolo/yolo26n.pt')          # COCO 사전학습 가중치에서 시작
model.train(
    data='/home/orin/yolo/coke_data.yaml',
    epochs=100, patience=20,                         # 20 에폭 동안 안 좋아지면 조기 종료
    imgsz=640, batch=8, device=0, workers=2, cache=False,   # 2026-11-29: batch 16 · workers 4 는 메모리 부족(OOM)으로 죽음
    project='/home/orin/yolo/runs', name='coke_yolo26n', exist_ok=True,
    plots=True, verbose=True,
)
metrics = model.val(data='/home/orin/yolo/coke_data.yaml', split='test')   # 학습에 안 쓴 테스트 세트로 최종 평가
print(f'TEST mAP50={metrics.box.map50:.3f} mAP50-95={metrics.box.map:.3f} P={metrics.box.mp:.3f} R={metrics.box.mr:.3f}')

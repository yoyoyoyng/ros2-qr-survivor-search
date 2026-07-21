# GitHub 공개 전 체크리스트

- [x] README의 GitHub ID를 `yoyoyoyng`으로 반영
- [ ] `package.xml`, `setup.py`, `LICENSE`의 이름과 이메일 변경
- [ ] 실제 로봇에서 카메라 토픽, LiDAR 방향, 속도 부호, Nav2 동작 확인
- [ ] README의 영상 링크가 GitHub에서 정상적으로 열리는지 확인
- [ ] 팀원 이름, 학번 등 개인정보가 포함된 보고서 원본은 업로드하지 않기

로컬 확인 명령:

```bash
python3 -m compileall -q qr_survivor_search launch tools setup.py
```

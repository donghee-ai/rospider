"""시나리오(임무)를 단계 객체로 정의하고 ROS 2 노드가 실행한다.

구조
- ``steps``: ``Step`` 추상 클래스와 구체 단계(센서 확인, 걷기, 장소로, 보기,
  기억, 찾아가기, 보고). 단계는 ROS 토픽·서비스·액션으로만 로봇과 말한다
- ``scenario``: yaml(``scenarios/*.yaml``) → ``Scenario``(단계 목록)
- ``mission_director``: 노드. 서비스로 시작·다음·상태·중단, 상태를 토픽으로.
  자동(auto)으로 끝까지, 또는 대화(OpenClaw 스킬 ``rospider-mission``)로
  한 단계씩

로봇 쪽은 공식 스택 + OpenClaw 연결 노드(``rospider_openclaw``) + 의미 지도
(``semantic_mapper``) 그대로. 실험-0026, 메모 18.
"""

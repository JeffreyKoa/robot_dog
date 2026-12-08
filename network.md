## D1机器狗导航网络结构图
以下是网络结构图

```mermaid
graph TD
    R1[HW无线路由器\n192.168.8.1]
    D1[D1\n192.168.8.11\n192.168.9.1有线]
    S1[5口交换机]
    C1[摄像头\n192.168.9.68]
    R2[4G边缘网关\n192.168.9.10 WAN 可改\n192.168.2.10 LAN 4G 不用]
    N1[安全算法盒子\n192.168.8.51 GE1 \n192.168.11.88 GE0 不用]
    N2[笔记本\n192.168.8.5]
    CLD1[互联网]

    CLD1 --- R1
    CLD1 --- R2
    R1 --- N1
    R1 --- N2
    R1 --- D1
    D1 --- S1
    S1 --- C1
    S1 --- R2

    classDef cloud fill:#028400,stroke:yellow,color:#fff
    classDef router fill:#0284c7,stroke:#0369a1,color:#fff
    classDef switch fill:#7c3aed,stroke:#5b21b6,color:#fff
    classDef node fill:#0891b2,stroke:#155e75,color:#fff
    class R1,R2 router
    class S1 switch
    class D1,C1,N1,N2 node
    class CLD1 cloud
```


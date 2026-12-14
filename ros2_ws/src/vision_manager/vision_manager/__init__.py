"""管理采集代次与锁框时间。两个检测器均使用单线程回调。"""
from engineer_msg.srv import TargetLock


class TargetSession:
    def __init__(self, node, reset):
        self.token = 0
        self.latest = 0
        self.layout_samples = 0
        self.target_index = 0
        self.reset = reset
        self.requested_at = 0
        self.node = node
        self.lock_service = node.create_service(TargetLock, '~/lock_target', self.lock)
        self.unlock_service = node.create_service(TargetLock, '~/unlock_target', self.unlock)

    def lock(self, request, response):
        if request.token <= self.latest:
            response.message = '锁框请求已过期'
            return response
        if request.layout and not 1 <= request.samples <= 100:
            response.message = '布局采样数应在 1 到 100 之间'
            return response
        self.target_index = request.target_index
        self.layout_samples = request.samples if request.layout else 0
        self.reset()
        self.latest = self.token = request.token
        self.requested_at = self.node.get_clock().now().nanoseconds
        response.accepted = True
        return response

    def unlock(self, request, response):
        # 即使解锁先到，也不能让旧的锁框请求重新生效。
        self.latest = max(self.latest, request.token)
        if self.token and request.token >= self.token:
            self.token = 0
            self.layout_samples = 0
            self.reset()
        response.accepted = True
        return response

    def eligible(self, header):
        stamp = header.stamp
        return self.token and stamp.sec * 10**9 + stamp.nanosec >= self.requested_at

"""Test-only tracker from neurohumanoid_ROS. See vendor/README.md (MIT)."""
from rclpy.node import Node
from std_srvs.srv import SetBool

from g1_interfaces.srv import ReserveArm


class ArmReservation:
    # вызывается под общей блокировкой контроллера трекинга
    def __init__(self):
        self.owner = ''

    def acquire(self, reservation_id, can_yield):
        if not reservation_id:
            return False
        if self.owner:
            return self.owner == reservation_id
        if not can_yield:
            return False
        self.owner = reservation_id
        return True

    def release(self, reservation_id):
        if self.owner != reservation_id or not reservation_id:
            return False
        self.owner = ''
        return True

    def can_move(self):
        return not self.owner


class MockTrackerNode(Node):
    # тестовый трекер, не подключается к роботу
    def __init__(self):
        super().__init__('mock_tracker')
        self.motion_busy = False
        self.reservation = ArmReservation()
        self.create_service(ReserveArm, '/loco/reserve_arm', self.reserve)
        self.create_service(SetBool, '/loco/mock_tracking', self.set_tracking)

    def reserve(self, request, response):
        if request.acquire:
            response.success = self.reservation.acquire(
                request.reservation_id, can_yield=not self.motion_busy)
        else:
            response.success = self.reservation.release(request.reservation_id)
        response.message = 'ok' if response.success else 'motion busy or arm reserved'
        return response

    def set_tracking(self, request, response):
        if request.data and not self.reservation.can_move():
            response.message = 'arm reserved'
            return response
        self.motion_busy = request.data
        response.success = True
        response.message = 'motion busy' if self.motion_busy else 'can yield'
        return response

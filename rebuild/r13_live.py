"""R13 controller with the tested R12 native registration acceptance path."""
from .r12_live import MR130
from .r13_mobile_recovery import DistinctStripController


class Controller(DistinctStripController):
    def choose_job(self,reason):
        self.active.recovery_reference=self.io.device.reference
        self.active.recovery_keyframes=tuple(self.registrar.keyframes)
        return super().choose_job(reason)

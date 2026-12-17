import time
from kinetiq import stage10 as app


class SearchDiagnostics(app.SearchPolicy):

    def observe(self,target,locked,near,width,at):

        plan = super().observe(
            target,locked,near,width,at
        )

        if target is not None:
            reason = (
                "BALL LOCKED" if locked
                else "BALL VISIBLE - UNSTABLE LOCK"
            )
        elif near:
            reason = "SEARCH BLOCKED - PROXIMITY HOLD"
        elif not self.seen:
            reason = "SEARCH BLOCKED - NO PREVIOUS LOCK"
        elif self.size >= .105:
            reason = "SEARCH BLOCKED - LAST TARGET TOO CLOSE"
        elif plan in app.SEARCH_PLANS:
            reason = "SEARCH REQUESTED - " + plan
        else:
            reason = "WAITING TO REACQUIRE"

        now = time.monotonic()

        if not hasattr(self,"logs"):
            self.logs = {}

        if now-self.logs.get(reason,-1e9) >= 2:
            print("[SEARCH] " + reason,flush=True)
            self.logs[reason] = now

        return plan


if __name__ == "__main__":
    app.SearchPolicy = SearchDiagnostics
    app.main()

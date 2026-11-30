"""Persistent session and image-record storage for the robot UART bridge."""

import json
import logging
import os
import re
import shutil
import tempfile
from datetime import datetime
from pathlib import Path


MAX_SESSIONS = 8
MAX_RECORDS_PER_SESSION = 0xFFFF
_SESSION_CODE = re.compile(r"^[A-Z][0-9]{6}$")


class SessionStore:
    def __init__(self, root: str | Path):
        self.root = Path(root).expanduser()
        self.root.mkdir(parents=True, exist_ok=True)
        self.sessions_path = self.root / "sessions.json"
        self.sessions = self._load_sessions()
        self._repair_active_flags()
        if not self.sessions:
            self.create_session()
        else:
            for session in self.sessions:
                self._write_session_meta(session)

    @staticmethod
    def _now_iso() -> str:
        return datetime.now().astimezone().isoformat(timespec="seconds")

    def _load_sessions(self) -> list[dict]:
        try:
            raw = json.loads(self.sessions_path.read_text(encoding="utf-8"))
        except FileNotFoundError:
            return []
        except (OSError, json.JSONDecodeError) as exc:
            logging.error("Could not read %s: %s", self.sessions_path, exc)
            return []

        if not isinstance(raw, list):
            logging.error("Ignoring malformed session database at %s", self.sessions_path)
            return []

        sessions = []
        used_ids = set()
        for item in raw:
            if not isinstance(item, dict):
                continue
            try:
                session_id = int(item["id"])
                code = str(item["code"])
                record_count = int(item.get("recCount", 0))
                flags = int(item.get("flags", 0)) & 0xFF
            except (KeyError, TypeError, ValueError):
                continue
            if not (1 <= session_id <= 255) or session_id in used_ids:
                continue
            if not _SESSION_CODE.fullmatch(code):
                continue
            used_ids.add(session_id)
            sessions.append(
                {
                    "id": session_id,
                    "code": code,
                    "recCount": max(0, min(MAX_RECORDS_PER_SESSION, record_count)),
                    "flags": flags,
                    "createdAt": str(item.get("createdAt") or self._now_iso()),
                }
            )
        return sessions[-MAX_SESSIONS:]

    def _repair_active_flags(self) -> None:
        active = [i for i, session in enumerate(self.sessions) if session["flags"] & 1]
        chosen = active[-1] if active else (len(self.sessions) - 1)
        changed = False
        for index, session in enumerate(self.sessions):
            expected = 1 if index == chosen else 0
            if session["flags"] != expected:
                session["flags"] = expected
                changed = True
        if changed:
            self._save_sessions()

    def _atomic_json(self, path: Path, value: object) -> None:
        path.parent.mkdir(parents=True, exist_ok=True)
        fd, temp_name = tempfile.mkstemp(prefix=f".{path.name}.", dir=path.parent)
        try:
            with os.fdopen(fd, "w", encoding="utf-8") as stream:
                json.dump(value, stream, ensure_ascii=True, indent=2)
                stream.write("\n")
                stream.flush()
                os.fsync(stream.fileno())
            os.replace(temp_name, path)
        except Exception:
            try:
                os.unlink(temp_name)
            except OSError:
                pass
            raise

    def _save_sessions(self) -> None:
        self._atomic_json(self.sessions_path, self.sessions)

    def _session_dir(self, session: dict) -> Path:
        return self.root / session["code"]

    def _write_session_meta(self, session: dict) -> None:
        folder = self._session_dir(session)
        folder.mkdir(parents=True, exist_ok=True)
        self._atomic_json(
            folder / "session_meta.json",
            {
                "id": session["id"],
                "code": session["code"],
                "createdAt": session["createdAt"],
                "recCount": session["recCount"],
                "active": bool(session["flags"] & 1),
            },
        )

    def current_session(self) -> dict | None:
        for session in self.sessions:
            if session["flags"] & 1:
                return dict(session)
        return None

    def ensure_current_session(self) -> dict:
        current = self.current_session()
        return current if current else self.create_session()

    def create_session(self) -> dict:
        if len(self.sessions) >= MAX_SESSIONS:
            oldest = self.sessions[0]
            archive_dir = self.root / "archive"
            archive_dir.mkdir(parents=True, exist_ok=True)
            old_dir = self._session_dir(oldest)
            if old_dir.exists():
                destination = archive_dir / oldest["code"]
                if destination.exists():
                    destination = archive_dir / f"{oldest['code']}_{oldest['id']:03d}"
                try:
                    old_dir.rename(destination)
                except OSError as exc:
                    raise OSError(f"Could not archive old session {old_dir}: {exc}") from exc
            self.sessions.pop(0)

        for session in self.sessions:
            session["flags"] &= ~1

        used_ids = {session["id"] for session in self.sessions}
        new_id = next((candidate for candidate in range(1, 256) if candidate not in used_ids), None)
        if new_id is None:
            raise RuntimeError("No free 8-bit session id")

        date_code = datetime.now().strftime("%d%m%y")
        used_codes = {session["code"] for session in self.sessions}
        prefix = next(
            (chr(ord("A") + i) for i in range(26) if chr(ord("A") + i) + date_code not in used_codes),
            None,
        )
        if prefix is None:
            raise RuntimeError("No available session code prefix for today")

        session = {
            "id": new_id,
            "code": prefix + date_code,
            "recCount": 0,
            "flags": 1,
            "createdAt": self._now_iso(),
        }
        self.sessions.append(session)
        self._save_sessions()
        self._write_session_meta(session)
        return dict(session)

    def delete_session(self, session_id: int) -> bool:
        target = next((s for s in self.sessions if s["id"] == session_id), None)
        if target is None:
            return False

        self.sessions.remove(target)
        if self.sessions and not any(s["flags"] & 1 for s in self.sessions):
            self.sessions[-1]["flags"] = 1
        self._save_sessions()
        folder = self._session_dir(target)
        if folder.exists():
            shutil.rmtree(folder)
        for session in self.sessions:
            self._write_session_meta(session)
        return True

    def add_record(
        self,
        session_id: int,
        image_path: str | Path,
        record_type: str,
        metadata: dict,
    ) -> dict | None:
        session = next((s for s in self.sessions if s["id"] == session_id), None)
        source = Path(image_path)
        if session is None or not source.is_file():
            return None
        if session["recCount"] >= MAX_RECORDS_PER_SESSION:
            logging.error("Session %s reached the 16-bit record limit", session["code"])
            return None

        record_id = session["recCount"] + 1
        prefix = "manual_snap" if record_type == "manual" else "crack"
        filename = f"{prefix}_{record_id:03d}.jpg"
        folder = self._session_dir(session)
        folder.mkdir(parents=True, exist_ok=True)
        destination = folder / filename
        temp_destination = folder / f".{filename}.tmp"
        shutil.copyfile(source, temp_destination)
        os.replace(temp_destination, destination)

        record = {
            "id": record_id,
            "type": record_type,
            "image": filename,
            "timestamp": self._now_iso(),
            **metadata,
        }
        self._atomic_json(folder / f"record_{record_id:03d}.json", record)
        session["recCount"] = record_id
        self._save_sessions()
        self._write_session_meta(session)
        return {**record, "session_id": session_id, "session_code": session["code"]}

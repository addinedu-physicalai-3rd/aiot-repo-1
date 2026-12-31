"""MySQL 8(PyMySQL) 및 인메모리 구현체를 지원하는 DB 리포지토리 계층."""

from __future__ import annotations

from abc import ABC, abstractmethod
from contextlib import contextmanager
from dataclasses import dataclass
from datetime import datetime, timezone
from typing import Iterator, Literal

import pymysql
from pymysql.cursors import DictCursor


class DuplicateRfidError(ValueError):
    """중복된 RFID UID를 삽입하거나 수정하려 할 때 발생하는 예외."""


@dataclass
class AdminRecord:
    id: int
    rfid_uid: str
    name: str
    is_active: bool
    created_at: datetime


@dataclass
class InspectionLogRecord:
    id: int
    timestamp: datetime
    pred_class: Literal["good", "defect"]
    confidence: float
    image_path: str
    is_false_positive: bool


class BaseRepository(ABC):
    """스마트 팩토리 2개 테이블 스키마용 추상 리포지토리 인터페이스."""

    @abstractmethod
    def list_admins(self) -> list[AdminRecord]:
        ...

    @abstractmethod
    def get_admin_by_id(self, admin_id: int) -> AdminRecord | None:
        ...

    @abstractmethod
    def get_admin_by_uid(self, rfid_uid: str) -> AdminRecord | None:
        ...

    @abstractmethod
    def create_admin(self, rfid_uid: str, name: str, is_active: bool = True) -> AdminRecord:
        ...

    @abstractmethod
    def update_admin(
        self,
        admin_id: int,
        *,
        rfid_uid: str | None = None,
        name: str | None = None,
        is_active: bool | None = None,
    ) -> AdminRecord | None:
        ...

    @abstractmethod
    def delete_admin(self, admin_id: int) -> bool:
        ...

    @abstractmethod
    def list_logs(
        self,
        limit: int = 100,
        offset: int = 0,
        pred_class: str | None = None,
    ) -> list[InspectionLogRecord]:
        ...

    @abstractmethod
    def create_log(
        self,
        pred_class: Literal["good", "defect"],
        confidence: float,
        image_path: str,
    ) -> InspectionLogRecord:
        ...

    @abstractmethod
    def set_log_false_positive(
        self,
        log_id: int,
        is_false_positive: bool,
    ) -> InspectionLogRecord | None:
        ...


class MySQLRepository(BaseRepository):
    """로컬 Docker MySQL 8 컨테이너에 연결되는 PyMySQL 리포지토리."""

    def __init__(
        self,
        host: str,
        port: int,
        database: str,
        user: str,
        password: str,
    ) -> None:
        self._conn_kwargs = {
            "host": host,
            "port": port,
            "database": database,
            "user": user,
            "password": password,
            "charset": "utf8mb4",
            "cursorclass": DictCursor,
            "autocommit": True,
            "connect_timeout": 5,
        }

    @contextmanager
    def _cursor(self) -> Iterator[DictCursor]:
        conn = pymysql.connect(**self._conn_kwargs)
        try:
            with conn.cursor() as cur:
                yield cur
        finally:
            conn.close()

    @staticmethod
    def _row_to_admin(row: dict) -> AdminRecord:
        return AdminRecord(
            id=int(row["id"]),
            rfid_uid=str(row["rfid_uid"]),
            name=str(row["name"]),
            is_active=bool(row["is_active"]),
            created_at=row["created_at"],
        )

    @staticmethod
    def _row_to_log(row: dict) -> InspectionLogRecord:
        return InspectionLogRecord(
            id=int(row["id"]),
            timestamp=row["timestamp"],
            pred_class=row["pred_class"],
            confidence=float(row["confidence"]),
            image_path=str(row["image_path"]),
            is_false_positive=bool(row["is_false_positive"]),
        )

    def list_admins(self) -> list[AdminRecord]:
        with self._cursor() as cur:
            cur.execute("SELECT id, rfid_uid, name, is_active, created_at FROM admins ORDER BY id ASC")
            return [self._row_to_admin(row) for row in cur.fetchall()]

    def get_admin_by_id(self, admin_id: int) -> AdminRecord | None:
        with self._cursor() as cur:
            cur.execute(
                "SELECT id, rfid_uid, name, is_active, created_at FROM admins WHERE id = %s",
                (admin_id,),
            )
            row = cur.fetchone()
            return self._row_to_admin(row) if row else None

    def get_admin_by_uid(self, rfid_uid: str) -> AdminRecord | None:
        with self._cursor() as cur:
            cur.execute(
                "SELECT id, rfid_uid, name, is_active, created_at FROM admins WHERE rfid_uid = %s",
                (rfid_uid,),
            )
            row = cur.fetchone()
            return self._row_to_admin(row) if row else None

    def create_admin(self, rfid_uid: str, name: str, is_active: bool = True) -> AdminRecord:
        try:
            with self._cursor() as cur:
                cur.execute(
                    "INSERT INTO admins (rfid_uid, name, is_active) VALUES (%s, %s, %s)",
                    (rfid_uid, name, is_active),
                )
                new_id = int(cur.lastrowid)
        except pymysql.err.IntegrityError as exc:
            raise DuplicateRfidError(f"RFID UID '{rfid_uid}' already exists.") from exc

        record = self.get_admin_by_id(new_id)
        assert record is not None
        return record

    def update_admin(
        self,
        admin_id: int,
        *,
        rfid_uid: str | None = None,
        name: str | None = None,
        is_active: bool | None = None,
    ) -> AdminRecord | None:
        fields: list[str] = []
        values: list[object] = []
        if rfid_uid is not None:
            fields.append("rfid_uid = %s")
            values.append(rfid_uid)
        if name is not None:
            fields.append("name = %s")
            values.append(name)
        if is_active is not None:
            fields.append("is_active = %s")
            values.append(is_active)

        if not fields:
            return self.get_admin_by_id(admin_id)

        values.append(admin_id)
        try:
            with self._cursor() as cur:
                cur.execute(f"UPDATE admins SET {', '.join(fields)} WHERE id = %s", tuple(values))
        except pymysql.err.IntegrityError as exc:
            raise DuplicateRfidError(f"RFID UID '{rfid_uid}' already exists.") from exc

        return self.get_admin_by_id(admin_id)

    def delete_admin(self, admin_id: int) -> bool:
        with self._cursor() as cur:
            affected = cur.execute("DELETE FROM admins WHERE id = %s", (admin_id,))
            return affected > 0

    def list_logs(
        self,
        limit: int = 100,
        offset: int = 0,
        pred_class: str | None = None,
    ) -> list[InspectionLogRecord]:
        with self._cursor() as cur:
            if pred_class in ("good", "defect"):
                cur.execute(
                    """
                    SELECT id, timestamp, pred_class, confidence, image_path, is_false_positive
                    FROM inspection_logs
                    WHERE pred_class = %s
                    ORDER BY id DESC
                    LIMIT %s OFFSET %s
                    """,
                    (pred_class, limit, offset),
                )
            else:
                cur.execute(
                    """
                    SELECT id, timestamp, pred_class, confidence, image_path, is_false_positive
                    FROM inspection_logs
                    ORDER BY id DESC
                    LIMIT %s OFFSET %s
                    """,
                    (limit, offset),
                )
            return [self._row_to_log(row) for row in cur.fetchall()]

    def create_log(
        self,
        pred_class: Literal["good", "defect"],
        confidence: float,
        image_path: str,
    ) -> InspectionLogRecord:
        with self._cursor() as cur:
            cur.execute(
                """
                INSERT INTO inspection_logs (pred_class, confidence, image_path, is_false_positive)
                VALUES (%s, %s, %s, FALSE)
                """,
                (pred_class, confidence, image_path),
            )
            new_id = int(cur.lastrowid)
            cur.execute(
                """
                SELECT id, timestamp, pred_class, confidence, image_path, is_false_positive
                FROM inspection_logs
                WHERE id = %s
                """,
                (new_id,),
            )
            row = cur.fetchone()
            assert row is not None
            return self._row_to_log(row)

    def set_log_false_positive(
        self,
        log_id: int,
        is_false_positive: bool,
    ) -> InspectionLogRecord | None:
        with self._cursor() as cur:
            cur.execute(
                "UPDATE inspection_logs SET is_false_positive = %s WHERE id = %s",
                (is_false_positive, log_id),
            )
            cur.execute(
                """
                SELECT id, timestamp, pred_class, confidence, image_path, is_false_positive
                FROM inspection_logs
                WHERE id = %s
                """,
                (log_id,),
            )
            row = cur.fetchone()
            return self._row_to_log(row) if row else None


class InMemoryRepository(BaseRepository):
    """단독 유닛 테스트용 TEST0001 시드 데이터가 포함된 인메모리 리포지토리."""

    def __init__(self, seed_default_admin: bool = True) -> None:
        self._admins: dict[int, AdminRecord] = {}
        self._logs: dict[int, InspectionLogRecord] = {}
        self._admin_seq = 0
        self._log_seq = 0
        if seed_default_admin:
            self.create_admin(rfid_uid="TEST0001", name="Test Admin", is_active=True)

    def list_admins(self) -> list[AdminRecord]:
        return [self._admins[k] for k in sorted(self._admins)]

    def get_admin_by_id(self, admin_id: int) -> AdminRecord | None:
        return self._admins.get(admin_id)

    def get_admin_by_uid(self, rfid_uid: str) -> AdminRecord | None:
        for admin in self._admins.values():
            if admin.rfid_uid == rfid_uid:
                return admin
        return None

    def create_admin(self, rfid_uid: str, name: str, is_active: bool = True) -> AdminRecord:
        if self.get_admin_by_uid(rfid_uid) is not None:
            raise DuplicateRfidError(f"RFID UID '{rfid_uid}' already exists.")
        self._admin_seq += 1
        record = AdminRecord(
            id=self._admin_seq,
            rfid_uid=rfid_uid,
            name=name,
            is_active=is_active,
            created_at=datetime.now(timezone.utc),
        )
        self._admins[record.id] = record
        return record

    def update_admin(
        self,
        admin_id: int,
        *,
        rfid_uid: str | None = None,
        name: str | None = None,
        is_active: bool | None = None,
    ) -> AdminRecord | None:
        existing = self._admins.get(admin_id)
        if existing is None:
            return None
        if rfid_uid is not None and rfid_uid != existing.rfid_uid:
            if self.get_admin_by_uid(rfid_uid) is not None:
                raise DuplicateRfidError(f"RFID UID '{rfid_uid}' already exists.")
            existing.rfid_uid = rfid_uid
        if name is not None:
            existing.name = name
        if is_active is not None:
            existing.is_active = is_active
        return existing

    def delete_admin(self, admin_id: int) -> bool:
        return self._admins.pop(admin_id, None) is not None

    def list_logs(
        self,
        limit: int = 100,
        offset: int = 0,
        pred_class: str | None = None,
    ) -> list[InspectionLogRecord]:
        items = [self._logs[k] for k in sorted(self._logs, reverse=True)]
        if pred_class in ("good", "defect"):
            items = [item for item in items if item.pred_class == pred_class]
        return items[offset : offset + limit]

    def create_log(
        self,
        pred_class: Literal["good", "defect"],
        confidence: float,
        image_path: str,
    ) -> InspectionLogRecord:
        self._log_seq += 1
        record = InspectionLogRecord(
            id=self._log_seq,
            timestamp=datetime.now(timezone.utc),
            pred_class=pred_class,
            confidence=confidence,
            image_path=image_path,
            is_false_positive=False,
        )
        self._logs[record.id] = record
        return record

    def set_log_false_positive(
        self,
        log_id: int,
        is_false_positive: bool,
    ) -> InspectionLogRecord | None:
        record = self._logs.get(log_id)
        if record is None:
            return None
        record.is_false_positive = is_false_positive
        return record

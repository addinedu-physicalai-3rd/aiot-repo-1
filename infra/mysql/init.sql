-- AIoT 스마트 팩토리 최소 2개 테이블 스키마 (MySQL 8)

CREATE DATABASE IF NOT EXISTS smart_factory
  DEFAULT CHARACTER SET utf8mb4
  DEFAULT COLLATE utf8mb4_unicode_ci;

USE smart_factory;

-- 1. 관리자 RFID 인증 및 CRUD 테이블
CREATE TABLE IF NOT EXISTS admins (
    id INT AUTO_INCREMENT PRIMARY KEY,
    rfid_uid VARCHAR(64) NOT NULL UNIQUE,
    name VARCHAR(100) NOT NULL,
    is_active BOOLEAN NOT NULL DEFAULT TRUE,
    created_at TIMESTAMP NOT NULL DEFAULT CURRENT_TIMESTAMP
) ENGINE=InnoDB DEFAULT CHARSET=utf8mb4;

-- 2. 비전 분류 로그 및 로컬 이미지 경로 테이블
CREATE TABLE IF NOT EXISTS inspection_logs (
    id INT AUTO_INCREMENT PRIMARY KEY,
    timestamp TIMESTAMP NOT NULL DEFAULT CURRENT_TIMESTAMP,
    pred_class ENUM('good', 'defect') NOT NULL,
    confidence FLOAT NOT NULL,
    image_path VARCHAR(255) NOT NULL,
    is_false_positive BOOLEAN NOT NULL DEFAULT FALSE,
    INDEX idx_inspection_timestamp (timestamp),
    INDEX idx_inspection_pred_class (pred_class)
) ENGINE=InnoDB DEFAULT CHARSET=utf8mb4;

-- 테스트용 초기 관리자 시드 데이터
INSERT IGNORE INTO admins (rfid_uid, name, is_active)
VALUES ('TEST0001', 'Test Admin', TRUE);

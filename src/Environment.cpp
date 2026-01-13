#include "Environment.h"
#include <algorithm>

// ============================================================================
// Environment Base Class
// ============================================================================

Environment::Environment(int width, int height)
    : m_width(width), m_height(height) {
    m_pixels.resize(static_cast<size_t>(width * height * 4), 255);
}

std::vector<uint8_t> Environment::getPixelData() const {
    return m_pixels;
}

int Environment::getWidth() const {
    return m_width;
}

int Environment::getHeight() const {
    return m_height;
}

// ============================================================================
// GridWorld
// ============================================================================

GridWorld::GridWorld(int width, int height, int cellSize)
    : Environment(width, height)
    , m_cellSize(cellSize)
    , m_targetX(width / 2.0f)
    , m_targetY(height / 2.0f) {
    int gridCols = (width + cellSize - 1) / cellSize;
    int gridRows = (height + cellSize - 1) / cellSize;
    m_obstacles.resize(gridRows, std::vector<bool>(gridCols, false));
}

void GridWorld::generate() {
    std::fill(m_pixels.begin(), m_pixels.end(), 255);

    // Draw grid lines
    for (int y = 0; y < m_height; ++y) {
        for (int x = 0; x < m_width; ++x) {
            if ((x % m_cellSize == 0) || (y % m_cellSize == 0)) {
                size_t idx = static_cast<size_t>((y * m_width + x) * 4);
                m_pixels[idx + 0] = 200;
                m_pixels[idx + 1] = 200;
                m_pixels[idx + 2] = 200;
                m_pixels[idx + 3] = 255;
            }
        }
    }

    // Draw target marker (red circle)
    int targetRadius = m_cellSize / 3;
    int tx = static_cast<int>(m_targetX);
    int ty = static_cast<int>(m_targetY);

    for (int dy = -targetRadius; dy <= targetRadius; ++dy) {
        for (int dx = -targetRadius; dx <= targetRadius; ++dx) {
            if (dx * dx + dy * dy <= targetRadius * targetRadius) {
                int px = tx + dx;
                int py = ty + dy;
                if (px >= 0 && px < m_width && py >= 0 && py < m_height) {
                    size_t idx = static_cast<size_t>((py * m_width + px) * 4);
                    m_pixels[idx + 0] = 255;
                    m_pixels[idx + 1] = 50;
                    m_pixels[idx + 2] = 50;
                    m_pixels[idx + 3] = 255;
                }
            }
        }
    }
}

void GridWorld::reset() {
    for (auto& row : m_obstacles) {
        std::fill(row.begin(), row.end(), false);
    }
    generate();
}

bool GridWorld::isLineAt(float x, float y) const {
    if (x < 0 || x >= m_width || y < 0 || y >= m_height) {
        return true;
    }

    int col = static_cast<int>(x) / m_cellSize;
    int row = static_cast<int>(y) / m_cellSize;

    if (row < 0 || row >= static_cast<int>(m_obstacles.size()) ||
        col < 0 || col >= static_cast<int>(m_obstacles[0].size())) {
        return true;
    }

    return m_obstacles[row][col];
}

void GridWorld::setTarget(float x, float y) {
    m_targetX = std::clamp(x, 0.0f, static_cast<float>(m_width - 1));
    m_targetY = std::clamp(y, 0.0f, static_cast<float>(m_height - 1));
}

void GridWorld::getTarget(float& x, float& y) const {
    x = m_targetX;
    y = m_targetY;
}

// ============================================================================
// ContinuousLine
// ============================================================================

ContinuousLine::ContinuousLine(int width, int height, int lineWidth)
    : Environment(width, height)
    , m_lineWidth(lineWidth) {}

void ContinuousLine::generate() {
    std::fill(m_pixels.begin(), m_pixels.end(), 255);
    generateBezierSCurve();

    // Draw line segments
    float halfWidth = m_lineWidth / 2.0f;

    for (size_t i = 1; i < m_linePoints.size(); ++i) {
        float x0 = m_linePoints[i - 1].first;
        float y0 = m_linePoints[i - 1].second;
        float x1 = m_linePoints[i].first;
        float y1 = m_linePoints[i].second;

        float dx = x1 - x0;
        float dy = y1 - y0;
        float length = std::sqrt(dx * dx + dy * dy);

        if (length < 0.001f) continue;

        dx /= length;
        dy /= length;

        float perpX = -dy;
        float perpY = dx;

        int steps = static_cast<int>(length) + 1;
        for (int s = 0; s <= steps; ++s) {
            float t = static_cast<float>(s) / steps;
            float cx = x0 + dx * length * t;
            float cy = y0 + dy * length * t;

            for (float w = -halfWidth; w <= halfWidth; w += 0.5f) {
                int px = static_cast<int>(cx + perpX * w);
                int py = static_cast<int>(cy + perpY * w);

                if (px >= 0 && px < m_width && py >= 0 && py < m_height) {
                    size_t idx = static_cast<size_t>((py * m_width + px) * 4);
                    m_pixels[idx + 0] = 30;
                    m_pixels[idx + 1] = 30;
                    m_pixels[idx + 2] = 30;
                    m_pixels[idx + 3] = 255;
                }
            }
        }
    }

    // Draw start marker (green)
    if (!m_linePoints.empty()) {
        int sx = static_cast<int>(m_linePoints.front().first);
        int sy = static_cast<int>(m_linePoints.front().second);
        int radius = m_lineWidth;

        for (int dy = -radius; dy <= radius; ++dy) {
            for (int dx = -radius; dx <= radius; ++dx) {
                if (dx * dx + dy * dy <= radius * radius) {
                    int px = sx + dx;
                    int py = sy + dy;
                    if (px >= 0 && px < m_width && py >= 0 && py < m_height) {
                        size_t idx = static_cast<size_t>((py * m_width + px) * 4);
                        m_pixels[idx + 0] = 50;
                        m_pixels[idx + 1] = 200;
                        m_pixels[idx + 2] = 50;
                        m_pixels[idx + 3] = 255;
                    }
                }
            }
        }
    }
}

void ContinuousLine::reset() {
    m_linePoints.clear();
    generate();
}

bool ContinuousLine::isLineAt(float x, float y) const {
    if (x < 0 || x >= m_width || y < 0 || y >= m_height) {
        return false;
    }

    int px = static_cast<int>(x);
    int py = static_cast<int>(y);
    size_t idx = static_cast<size_t>((py * m_width + px) * 4);

    return m_pixels[idx] < 100;
}

void ContinuousLine::setLineWidth(int width) {
    m_lineWidth = std::max(1, width);
}

std::pair<float, float> ContinuousLine::getStartPosition() const {
    if (m_linePoints.empty()) {
        return { 50.0f, static_cast<float>(m_height) - 50.0f };
    }
    return m_linePoints.front();
}

float ContinuousLine::getStartAngle() const {
    if (m_linePoints.size() < 2) {
        return -3.14159f / 4.0f; // 45 degrees up-right
    }
    float dx = m_linePoints[1].first - m_linePoints[0].first;
    float dy = m_linePoints[1].second - m_linePoints[0].second;
    return std::atan2(dy, dx);
}

void ContinuousLine::generateBezierSCurve() {
    m_linePoints.clear();

    float margin = 50.0f;

    // S-curve from bottom-left to top-right
    // P0: bottom-left
    // P1: control point (pulls curve right)
    // P2: control point (pulls curve left)
    // P3: top-right
    std::pair<float, float> p0 = { margin, static_cast<float>(m_height) - margin };
    std::pair<float, float> p1 = { m_width * 0.75f, static_cast<float>(m_height) - margin };
    std::pair<float, float> p2 = { m_width * 0.25f, margin };
    std::pair<float, float> p3 = { static_cast<float>(m_width) - margin, margin };

    int numPoints = 200;
    for (int i = 0; i <= numPoints; ++i) {
        float t = static_cast<float>(i) / numPoints;
        m_linePoints.push_back(cubicBezier(t, p0, p1, p2, p3));
    }
}

std::pair<float, float> ContinuousLine::cubicBezier(
    float t,
    std::pair<float, float> p0,
    std::pair<float, float> p1,
    std::pair<float, float> p2,
    std::pair<float, float> p3
) const {
    float u = 1.0f - t;
    float u2 = u * u;
    float u3 = u2 * u;
    float t2 = t * t;
    float t3 = t2 * t;

    float x = u3 * p0.first + 3 * u2 * t * p1.first + 3 * u * t2 * p2.first + t3 * p3.first;
    float y = u3 * p0.second + 3 * u2 * t * p1.second + 3 * u * t2 * p2.second + t3 * p3.second;

    return { x, y };
}
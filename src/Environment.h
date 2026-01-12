#ifndef ENVIRONMENT_H
#define ENVIRONMENT_H

#include <vector>
#include <cstdint>
#include <cmath>

class Environment {
public:
    Environment(int width, int height);
    virtual ~Environment() = default;

    virtual void generate() = 0;
    virtual void reset() = 0;
    virtual bool isLineAt(float x, float y) const = 0;
    virtual std::vector<uint8_t> getPixelData() const;

    int getWidth() const;
    int getHeight() const;

protected:
    int m_width;
    int m_height;
    std::vector<uint8_t> m_pixels; // RGBA format
};

class GridWorld : public Environment {
public:
    GridWorld(int width, int height, int cellSize);
    ~GridWorld() override = default;

    void generate() override;
    void reset() override;
    bool isLineAt(float x, float y) const override;

    void setTarget(float x, float y);
    void getTarget(float& x, float& y) const;

private:
    int m_cellSize;
    float m_targetX, m_targetY;
    std::vector<std::vector<bool>> m_obstacles;
};

class ContinuousLine : public Environment {
public:
    ContinuousLine(int width, int height, int lineWidth);
    ~ContinuousLine() override = default;

    void generate() override;
    void reset() override;
    bool isLineAt(float x, float y) const override;

    void setLineWidth(int width);

    std::pair<float, float> getStartPosition() const;
    float getStartAngle() const;

private:
    int m_lineWidth;
    std::vector<std::pair<float, float>> m_linePoints;

    void generateBezierSCurve();
    std::pair<float, float> cubicBezier(
        float t,
        std::pair<float, float> p0,
        std::pair<float, float> p1,
        std::pair<float, float> p2,
        std::pair<float, float> p3
    ) const;
};

#endif // ENVIRONMENT_H
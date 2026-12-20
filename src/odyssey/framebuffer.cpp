#include <algorithm>
#include <cmath>
#include <cstdlib>

#include "framebuffer.hpp"

namespace odyssey::dashboard {

Framebuffer::Framebuffer(int width, int height)
    : width_(width),
      height_(height),
      clipX1_(width - 1),
      clipY1_(height - 1),
      pixels_(static_cast<std::size_t>(width) * height, 0) {}

int Framebuffer::width() const { return width_; }

int Framebuffer::height() const { return height_; }

std::uint32_t* Framebuffer::data() { return pixels_.data(); }

const std::uint32_t* Framebuffer::data() const { return pixels_.data(); }

std::uint32_t Framebuffer::pixel(int x, int y) const {
    if (x < 0 || y < 0 || x >= width_ || y >= height_) return 0;
    return pixels_[static_cast<std::size_t>(y) * width_ + x];
}

void Framebuffer::setClip(int x0, int y0, int x1, int y1) {
    clipX0_ = std::max(0, std::min(x0, x1));
    clipY0_ = std::max(0, std::min(y0, y1));
    clipX1_ = std::min(width_ - 1, std::max(x0, x1));
    clipY1_ = std::min(height_ - 1, std::max(y0, y1));
}

void Framebuffer::resetClip() { setClip(0, 0, width_ - 1, height_ - 1); }

void Framebuffer::setPixel(int x, int y, std::uint32_t color) {
    if (x < clipX0_ || y < clipY0_ || x > clipX1_ || y > clipY1_) return;
    pixels_[static_cast<std::size_t>(y) * width_ + x] = color;
}

void Framebuffer::clear(std::uint32_t color) { std::fill(pixels_.begin(), pixels_.end(), color); }

void Framebuffer::fillRect(int x, int y, int width, int height, std::uint32_t color) {
    const int x0 = std::max(x, clipX0_);
    const int y0 = std::max(y, clipY0_);
    const int x1 = std::min(x + width - 1, clipX1_);
    const int y1 = std::min(y + height - 1, clipY1_);
    for (int row = y0; row <= y1; row++)
        std::fill_n(pixels_.begin() + static_cast<std::ptrdiff_t>(row) * width_ + x0,
                    std::max(0, x1 - x0 + 1), color);
}

void Framebuffer::drawRect(int x, int y, int width, int height, std::uint32_t color) {
    if (width <= 0 || height <= 0) return;
    fillRect(x, y, width, 1, color);
    fillRect(x, y + height - 1, width, 1, color);
    fillRect(x, y, 1, height, color);
    fillRect(x + width - 1, y, 1, height, color);
}

void Framebuffer::drawLine(int x0, int y0, int x1, int y1, std::uint32_t color) {
    // Bresenham; lines are short, so per-pixel clipping is cheap enough
    const int dx = std::abs(x1 - x0);
    const int dy = -std::abs(y1 - y0);
    const int stepX = x0 < x1 ? 1 : -1;
    const int stepY = y0 < y1 ? 1 : -1;
    int error = dx + dy;
    while (true) {
        setPixel(x0, y0, color);
        if (x0 == x1 && y0 == y1) break;
        const int doubled = 2 * error;
        if (doubled >= dy) {
            error += dy;
            x0 += stepX;
        }
        if (doubled <= dx) {
            error += dx;
            y0 += stepY;
        }
    }
}

void Framebuffer::fillCircle(int centerX, int centerY, int radius, std::uint32_t color) {
    if (radius < 0) return;
    for (int dy = -radius; dy <= radius; dy++) {
        const int half = static_cast<int>(std::sqrt(static_cast<float>(radius * radius - dy * dy)));
        fillRect(centerX - half, centerY + dy, 2 * half + 1, 1, color);
    }
}

void Framebuffer::fillConvexPolygon(const std::vector<Point>& points, std::uint32_t color) {
    if (points.size() < 3) return;
    float minY = points[0].y;
    float maxY = points[0].y;
    for (const Point& point : points) {
        minY = std::min(minY, point.y);
        maxY = std::max(maxY, point.y);
    }
    // a pixel is inside when its center (x + 0.5, y + 0.5) is
    for (int y = static_cast<int>(std::ceil(minY - 0.5f)); y <= static_cast<int>(std::floor(maxY - 0.5f));
         y++) {
        const float sampleY = y + 0.5f;
        float left = INFINITY;
        float right = -INFINITY;
        for (std::size_t i = 0; i < points.size(); i++) {
            const Point& a = points[i];
            const Point& b = points[(i + 1) % points.size()];
            if ((a.y <= sampleY && b.y > sampleY) || (b.y <= sampleY && a.y > sampleY)) {
                const float x = a.x + (sampleY - a.y) * (b.x - a.x) / (b.y - a.y);
                left = std::min(left, x);
                right = std::max(right, x);
            }
        }
        if (left > right) continue;
        const int x0 = static_cast<int>(std::ceil(left - 0.5f));
        const int x1 = static_cast<int>(std::floor(right - 0.5f));
        fillRect(x0, y, x1 - x0 + 1, 1, color);
    }
}

int Framebuffer::drawText(int x, int y, const Font& font, std::uint32_t color,
                          const std::string& text) {
    int cursor = x;
    for (const char character : text) {
        const int code = static_cast<unsigned char>(character);
        const int glyph = (code >= 32 && code <= 126 ? code : '?') - 32;
        const std::uint16_t* rows = font.rows + glyph * font.height;
        for (int row = 0; row < font.height; row++)
            for (int column = 0; column < font.width; column++)
                if (rows[row] & (0x8000 >> column)) setPixel(cursor + column, y + row, color);
        cursor += font.width;
    }
    return cursor - x;
}

int Framebuffer::textWidth(const Font& font, const std::string& text) {
    return static_cast<int>(text.size()) * font.width;
}

} // namespace odyssey::dashboard

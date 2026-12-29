#include "point_protocol.h"

#include <cmath>

namespace pointprotocol
{
Transfer::Transfer(const QVector<QVector3D> &points) : path(points) {}

bool Transfer::matches(const QVector<QVector3D> &points) const
{
    return path == points;
}

int Transfer::readRequests(const QByteArray &bytes)
{
    // Legacy peers send bare tokens. Also accept CR, LF and NUL delimiters.
    // Keep at most one incomplete token across socket reads. Invalid text is
    // discarded through its delimiter so a suffix never becomes a robot command.
    int requests = 0;
    int inFrame = 0;
    for (char byte : bytes)
    {
        if (byte == '\r' || byte == '\n' || byte == '\0')
        {
            requests += inFrame;
            inFrame = 0;
            partial.clear();
            invalid = false;
            continue;
        }
        if (invalid)
            continue;
        partial.append(byte);
        if (partial == "begin" || partial == "end")
        {
            ++inFrame;
            partial.clear();
        }
        else if (!QByteArrayLiteral("begin").startsWith(partial) &&
                 !QByteArrayLiteral("end").startsWith(partial))
        {
            invalid = true;
            inFrame = 0;
            partial.clear();
        }
    }
    return requests + inFrame;
}

QByteArray Transfer::reply(int liftMillimetres) const
{
    if (path.isEmpty())
        return {};
    if (finished())
        return QByteArrayLiteral("All points have been sent.\r");

    const auto &point = path.at(index);
    // Preserve the controller's Y calibration and user-adjustable torch lift.
    const float x = point.x() * 1000;
    const float y = point.y() * 1000 - 13;
    const float z = point.z() * 1000 + liftMillimetres;
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z))
        return {};
    return QByteArray::number(x) + ',' + QByteArray::number(y) + ',' + QByteArray::number(z) + '\r';
}

void Transfer::advance()
{
    if (index < path.size())
        ++index;
}

bool Transfer::finished() const
{
    return !path.isEmpty() && index == path.size();
}

void Transfer::rewind()
{
    if (finished())
    {
        index = 0;
        partial.clear();
        invalid = false;
    }
}
} // namespace pointprotocol

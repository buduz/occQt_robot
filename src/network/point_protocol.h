#pragma once

#include <QByteArray>
#include <QVector3D>
#include <QVector>

namespace pointprotocol
{
// One client owns a snapshot of the route and an independent command decoder.
// Both "begin" and "end" ask for the next point, as in the XB7 controller.
class Transfer
{
public:
    explicit Transfer(const QVector<QVector3D> &points = {});
    bool matches(const QVector<QVector3D> &points) const;
    int readRequests(const QByteArray &bytes);

    // A reply includes the trailing CR. Advance only after a successful write.
    QByteArray reply(int liftMillimetres) const;
    void advance();
    bool finished() const;
    void rewind();

private:
    QVector<QVector3D> path;
    int index = 0;
    QByteArray partial;
    bool invalid = false;
};
} // namespace pointprotocol

#include "point_protocol.h"

#include <iostream>
#include <limits>

#define CHECK(condition)                                                                           \
    do                                                                                             \
    {                                                                                              \
        if (!(condition))                                                                          \
        {                                                                                          \
            std::cerr << "Failed at line " << __LINE__ << ": " << #condition << '\n';              \
            return 1;                                                                              \
        }                                                                                          \
    } while (false)

int main()
{
    using pointprotocol::Transfer;
    QVector<QVector3D> path{{0.25f, -0.5f, 0.125f}, {0, 0, 0}};
    Transfer session(path);
    CHECK(session.matches(path));
    CHECK(session.readRequests("be") == 0);
    CHECK(session.readRequests("gin") == 1);
    CHECK(session.reply(10) == "250,-513,135\r");
    CHECK(session.reply(10) == "250,-513,135\r"); // No advance until write succeeds.
    session.advance();
    session.rewind(); // Early resend should not interrupt an in-progress route.
    CHECK(session.readRequests("end\r\n") == 1);
    CHECK(session.reply(0) == "0,-13,0\r");
    session.advance();
    CHECK(session.finished());
    CHECK(session.reply(12) == "All points have been sent.\r");
    session.advance();
    CHECK(session.finished());
    session.rewind();
    CHECK(!session.finished());
    CHECK(session.reply(10) == "250,-513,135\r");

    CHECK(session.readRequests("beginenden") == 2);
    CHECK(session.readRequests("d\r\nbegin\n") == 2);
    CHECK(session.readRequests(QByteArray("begin\0end", 9)) == 2);
    CHECK(session.readRequests("otherend\r") == 0);
    CHECK(session.readRequests("beginXYZ\n") == 0);
    CHECK(session.readRequests(QByteArray(65536, 'a')) == 0);
    CHECK(session.readRequests("end\rbegin\r") == 1);
    CHECK(session.readRequests("be") == 0);
    Transfer replacement(path);
    CHECK(replacement.readRequests("gin\r") == 0);
    CHECK(replacement.readRequests("begin") == 1);

    path[0].setY(1);
    CHECK(!session.matches(path));
    CHECK(!session.matches({}));
    CHECK(Transfer().reply(0).isEmpty());
    CHECK(!Transfer().finished());
    path[0].setX(std::numeric_limits<float>::infinity());
    CHECK(Transfer(path).reply(0).isEmpty());
    return 0;
}

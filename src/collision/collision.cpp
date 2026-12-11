#include "collision/collision.h"
#include "render/render.h"

// TODO(B): 实现坐标系变换 + 包围盒判断。现在永远返回“没碰到”
bool checkNext(const Scene& s, int i, Contact& out) {
    (void)s; (void)i; (void)out;
    return false;
}

void detectContacts(const Scene& s, std::vector<Contact>& out) {
    out.clear();
    for (int i = 0; i + 1 < (int)s.dominoes.size(); ++i) {
        Contact c;
        if (checkNext(s, i, c)) out.push_back(c);
    }
}

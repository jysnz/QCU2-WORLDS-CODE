#include "auton_select.hpp"
#include "autonomous.hpp"
#include "run_log.hpp"
#include "pros/misc.hpp"
#include <atomic>
#include <cstdio>
#include <cstring>
#include <iterator>

namespace autonSelect {

namespace {

struct Routine {
    const char *key;   // what is saved on the SD card: the function's name
    const char *label; // shown on the brain screen
    const char *note;  // second line on its card
    void (*run)();
};

// ── The AUTONS list ──
// To offer another routine, add a line here (its function is declared in autonomous.hpp).
// The first one is the default when nothing has been saved.
const Routine kRoutines[] = {
    {"auto_30sec_auto", "auto_30sec_auto", "", auto_30sec_auto},
    {"new_route_copy_real", "NEW ROUTE COPY REAL", "full routine", new_route_copy_real},
    {"new_route", "NEW ROUTE", "short auto", new_route},
    {"finalllllllllllllllll", "FINAL", "full routine", finalllllllllllllllll},
    {"finallll_skills", "FINAL SKILLS", "skills", finallll_skills},
    {"skills", "SKILLS", "skills", skills},
    {"new_optimal", "NEW OPTIMAL", "empty so far", new_optimal},
};
constexpr int kCount = (int)std::size(kRoutines);
static_assert(kCount <= 10, "the AUTONS page fits 10 routines");

const char *const kSavePath = "/usd/auton.txt";

std::atomic<int> current{0}; // written by the screen task, read by autonomous()

} // namespace

const std::vector<dashboard::AutonChoice> &choices() {
    static const std::vector<dashboard::AutonChoice> list = [] {
        std::vector<dashboard::AutonChoice> out;
        for (const Routine &r : kRoutines) out.push_back({r.label, r.note});
        return out;
    }();
    return list;
}

void load() {
    if (!pros::usd::is_installed()) return;
    FILE *file = std::fopen(kSavePath, "r");
    if (!file) return;
    char key[64] = "";
    if (std::fscanf(file, "%63s", key) == 1) {
        for (int i = 0; i < kCount; i++)
            if (std::strcmp(key, kRoutines[i].key) == 0) current = i;
    }
    std::fclose(file);
}

int selected() { return current; }

bool select(int index) {
    if (index < 0 || index >= kCount) return false;
    current = index;
    if (!pros::usd::is_installed()) return false;
    FILE *file = std::fopen(kSavePath, "w");
    if (!file) return false;
    bool written = std::fprintf(file, "%s\n", kRoutines[index].key) > 0;
    return std::fclose(file) == 0 && written;
}

void run() {
    const Routine &r = kRoutines[current];
    runlog::event("auton %s", r.key);
    r.run();
}

} // namespace autonSelect

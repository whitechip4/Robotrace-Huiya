#ifndef HUIYA_CORE_INC_PARAM_BOARD_H_
#define HUIYA_CORE_INC_PARAM_BOARD_H_
#include "param_journal.h"
enum {
  kParamBoardSchema = 0x48595031,
  kParamBoardCalFirst = 64,
  kParamBoardCalWords = 32
};
typedef enum {
  kParamBoardLoading,
  kParamBoardBlankScan,
  kParamBoardReady,
  kParamBoardSaving,
  kParamBoardFailed
} ParamBoardPhase;
typedef struct {
  ParamJournal journal;
  ParamSnapshot snapshot, staged;
  uint32_t blank_offset;
  ParamBoardPhase phase;
  ParamError error;
  bool loaded, blank, save_allowed, cancel_requested, commit_started;
} ParamBoard;
// One task owns every call. Boot initialization only reads; it never erases.
ParamError ParamBoardInit(ParamBoard* state, const ParamFlashIo* io,
                          uint32_t now_ms);
// Each call performs <=one bounded journal callback. Writes require actual
// maintenance quiescence on every call, not merely a stale start permission.
ParamError ParamBoardStep(ParamBoard* state, uint32_t now_ms, bool maintenance);
// Only supplied sides are replaced. All other snapshot entries survive exactly.
// Unknown schema and nonblank/unreadable regions are never initialized/erased.
ParamError ParamBoardSave(ParamBoard* state, const uint32_t words[2][32],
                          uint8_t side_mask, uint32_t now_ms, bool maintenance);
// Revoke all not-yet-started writes. An already-started final commit is only
// polled/read back; keep maintenance quiescent until completion/failure.
void ParamBoardCancel(ParamBoard* state);
bool ParamBoardWords(const ParamBoard* state, unsigned side,
                     uint32_t words[32]);
#endif

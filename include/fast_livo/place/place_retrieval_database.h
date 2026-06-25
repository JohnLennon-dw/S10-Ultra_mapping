#ifndef FAST_LIVO_PLACE_PLACE_RETRIEVAL_DATABASE_H_
#define FAST_LIVO_PLACE_PLACE_RETRIEVAL_DATABASE_H_

#include "fast_livo/place/place_retrieval_types.h"

namespace fast_livo::place
{

class PlaceRetrievalDatabase
{
public:
  void Clear();
  void AddCommittedEntry(const PlaceEntry &entry);
  void AddCommittedEntries(const std::vector<PlaceEntry> &entries);
  std::size_t Size() const;
  const std::vector<PlaceEntry> &Entries() const;

private:
  static bool IsAcceptedForDatabase(const PlaceEntry &entry);

  std::vector<PlaceEntry> entries_;
};

} // namespace fast_livo::place

#endif

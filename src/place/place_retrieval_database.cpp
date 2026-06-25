#include "fast_livo/place/place_retrieval_database.h"

#include <algorithm>

namespace fast_livo::place
{

void PlaceRetrievalDatabase::Clear()
{
  entries_.clear();
}

void PlaceRetrievalDatabase::AddCommittedEntry(const PlaceEntry &entry)
{
  if (!IsAcceptedForDatabase(entry))
  {
    return;
  }

  const auto iter = std::lower_bound(entries_.begin(),
                                     entries_.end(),
                                     entry.keyframe_id,
                                     [](const PlaceEntry &lhs, const std::uint64_t rhs_id) {
                                       return lhs.keyframe_id < rhs_id;
                                     });
  if (iter != entries_.end() && iter->keyframe_id == entry.keyframe_id)
  {
    *iter = entry;
  }
  else
  {
    entries_.insert(iter, entry);
  }
}

void PlaceRetrievalDatabase::AddCommittedEntries(const std::vector<PlaceEntry> &entries)
{
  for (const auto &entry : entries)
  {
    AddCommittedEntry(entry);
  }
}

std::size_t PlaceRetrievalDatabase::Size() const
{
  return entries_.size();
}

const std::vector<PlaceEntry> &PlaceRetrievalDatabase::Entries() const
{
  return entries_;
}

bool PlaceRetrievalDatabase::IsAcceptedForDatabase(const PlaceEntry &entry)
{
  return entry.is_committed &&
         entry.descriptor_ready &&
         entry.runtime_snapshot.state == fast_livo::runtime::RuntimeState::kTracking &&
         entry.descriptor.rows() > 0 &&
         entry.descriptor.cols() > 0;
}

} // namespace fast_livo::place

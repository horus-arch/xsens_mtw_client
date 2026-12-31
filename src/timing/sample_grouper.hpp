/**
 * @file sample_grouper.hpp
 * @brief Puts the samples of single sensors together to frames, for who wants that.
 */

#pragma once

#include <cstddef>
#include <cstdint>
#include <map>
#include <optional>
#include <vector>

#include "connection/packet.hpp"

namespace xsens_mtw_client
{

/**
 * @brief Collects samples, and gives each frame once, in the right order.
 *
 * A frame is ready when all sensors are in. It waits for a late one only until some newer frames
 * have begun, and not at all for a sensor that has been missing for some time.
 */
class SampleGrouper
{
public:
  /**
   * @brief Makes the grouper.
   * @param sensors How many sensors there are.
   * @param longest_wait A frame is closed when so many newer ones have begun.
   * @param patience A sensor that is missing in so many frames is not waited for until it is back.
   */
  SampleGrouper(std::size_t sensors, int longest_wait, int patience);

  /**
   * @brief Takes one sample. Those of one sensor must come in the right order, each once.
   * @param counter Its counter: the same for all sensors at one moment.
   * @param arrival When it arrived.
   * @param sample The sample.
   * @param ready Gets the frames that are ready now, at its end.
   */
  void add(
    std::uint16_t counter, Clock::time_point arrival, const Sample & sample,
    std::vector<Frame> & ready);

  /**
   * @brief Closes all frames: nothing more comes for them.
   * @param ready Gets them, at its end.
   */
  void flush(std::vector<Frame> & ready);

private:
  /**
   * @brief Continues the counter of 16 bits, which starts at 0 again and again.
   * @param counter The counter of a sample.
   * @return A counter that goes on.
   */
  [[nodiscard]] std::int64_t unwrap(std::uint16_t counter) const;

  /**
   * @brief Checks if all sensors are in that a frame waits for.
   * @param frame The frame.
   * @return True when it is ready.
   */
  [[nodiscard]] bool isReady(const Frame & frame) const;

  /**
   * @brief Closes the oldest frame.
   * @param ready Gets it, at its end.
   */
  void close(std::vector<Frame> & ready);

  std::size_t longest_wait_; /**< newer frames that may begin */
  int patience_;             /**< frames that a sensor may miss */

  std::map<std::int64_t, Frame> open_; /**< the frames that wait, by their counter */
  std::vector<int> missed_;            /**< for each sensor: frames since its last sample */
  std::optional<std::int64_t> closed_; /**< counter of the last frame that was closed */
  Clock::time_point last_arrival_;     /**< of the last sample */
  Clock::time_point last_time_;        /**< of the last frame */
};

}  // namespace xsens_mtw_client

# frozen_string_literal: true

# One parts catalogue across the suite (Snakie epic #1445).
#
# The shared catalogue lives in github.com/kevinmcaleer/snakie-parts: one
# folder per part, with an index.json its Action builds. Snakie, BetterCAD and
# this site all read it, so a part fixed anywhere is fixed everywhere.
#
# At build time this reads index.json and makes a page for every part at
# /parts/<id>/ (layout catalogue_part), plus a page for each of a part's old
# names (aliases) that sends people on to the real one. site.data["snakie_parts"]
# holds the index for /parts/ and anything else that lists parts.
#
# If GitHub can't be reached, the copy committed in _data/snakie_parts.json is
# used, so the pages never vanish. Set KR_OFFLINE=1 (or `snakie_parts: false`
# in _config.yml) to skip the network.
#
# Refresh the committed copy with:
#   ruby web/_plugins/snakie_parts.rb --write web/_data/snakie_parts.json

require "json"
require "net/http"
require "uri"

module KevsRobots
  module SnakieParts
    REPO = "kevinmcaleer/snakie-parts"
    RAW = "https://raw.githubusercontent.com/#{REPO}/main/"
    TIMEOUT = 8
    ID_RE = /\A[a-z0-9][a-z0-9-]*\z/

    module_function

    # The index, or nil when it can't be read or isn't one we understand.
    def fetch(log = nil)
      body = get("#{RAW}index.json", log)
      body && parse(body, log)
    end

    def parse(text, log = nil)
      data = JSON.parse(text)
      return nil unless data.is_a?(Hash) && data["schema"] == 1 && data["parts"].is_a?(Array)

      data
    rescue JSON::ParserError => e
      log&.call("index.json: #{e.message}")
      nil
    end

    # Parts that can have a page: a safe id, and not hidden by a report.
    def listable(index)
      Array(index && index["parts"]).select { |p| p.is_a?(Hash) && p["id"].to_s.match?(ID_RE) }
    end

    # alias => real id, leaving out any alias that is also a real id.
    def aliases(parts)
      ids = parts.map { |p| p["id"] }
      parts.each_with_object({}) do |p, out|
        Array(p["aliases"]).each do |a|
          a = a.to_s
          next unless a.match?(ID_RE) && !ids.include?(a) && !out.key?(a)

          out[a] = p["id"]
        end
      end
    end

    # "Made by Kev · 3D model by Priya" (+ how many more), as Snakie shows it.
    def credit_line(credits, max = 3)
      list = Array(credits).select { |c| c.is_a?(Hash) }
      return "" if list.empty?

      made = list.select { |c| c["made"] }
      rest = list.reject { |c| c["made"] }
      bits = []
      bits << "Made by #{made.map { |c| c['name'] || c['login'] }.uniq.join(' and ')}" unless made.empty?
      rest.each do |c|
        what = Array(c["what"]).first.to_s
        who = c["name"] || c["login"]
        bits << (what.empty? ? "Improved by #{who}" : "#{what[0].upcase}#{what[1..]} by #{who}")
      end
      shown = bits.first(max)
      more = bits.size - shown.size
      shown.join(" · ") + (more.positive? ? " · #{more} more" : "")
    end

    def get(url, log, redirects: 3)
      uri = URI(url)
      req = Net::HTTP::Get.new(uri)
      req["User-Agent"] = "kevsrobots-site-build"
      res = Net::HTTP.start(uri.host, uri.port, use_ssl: uri.scheme == "https",
                                                open_timeout: TIMEOUT, read_timeout: TIMEOUT) do |http|
        http.request(req)
      end
      case res
      when Net::HTTPSuccess then res.body.to_s.dup.force_encoding("UTF-8")
      when Net::HTTPRedirection
        redirects.positive? ? get(res["location"], log, redirects: redirects - 1) : nil
      else
        log&.call("#{url}: HTTP #{res.code}")
        nil
      end
    rescue StandardError => e
      log&.call("#{url}: #{e.class}: #{e.message}")
      nil
    end
  end
end

if defined?(Jekyll)
  module KevsRobots
    # A page that exists only because the catalogue has a part.
    class CataloguePartPage < Jekyll::PageWithoutAFile
      def initialize(site, dir, data)
        super(site, site.source, dir, "index.html")
        self.data = data
        self.content = ""
      end
    end

    class SnakiePartsGenerator < Jekyll::Generator
      safe true
      priority :high

      def generate(site)
        log = ->(msg) { Jekyll.logger.warn("Parts catalogue:", msg) }
        offline = ENV["KR_OFFLINE"] == "1" || site.config["snakie_parts"] == false
        fresh = offline ? nil : SnakieParts.fetch(log)
        index = fresh || site.data["snakie_parts"]
        index = SnakieParts.parse(JSON.generate(index)) if index && !fresh
        unless index
          log.call("no index (offline and no _data/snakie_parts.json); no part pages")
          return
        end
        site.data["snakie_parts"] = index

        parts = SnakieParts.listable(index)
        parts.each do |p|
          site.pages << CataloguePartPage.new(site, "parts/#{p['id']}", {
            "layout" => "catalogue_part",
            "title" => p["name"],
            "description" => p["description"].to_s.empty? ? "#{p['name']} in the shared parts catalogue" : p["description"],
            "part" => p,
            "credit_line" => SnakieParts.credit_line(p["credits"]),
            "hide_likes_and_comments" => true
          })
        end
        SnakieParts.aliases(parts).each do |from, to|
          site.pages << CataloguePartPage.new(site, "parts/#{from}", {
            "layout" => "redirect",
            "redirect" => "/parts/#{to}/",
            "sitemap" => false
          })
        end
        Jekyll.logger.info("Parts catalogue:", "#{parts.size} part pages from #{fresh ? 'GitHub' : '_data/snakie_parts.json'}")
      end
    end
  end
end

# ruby snakie_parts.rb --write OUT.json
if $PROGRAM_NAME == __FILE__
  out = ARGV[ARGV.index("--write").to_i + 1] if ARGV.include?("--write")
  abort "usage: ruby #{File.basename(__FILE__)} --write OUT.json" unless out

  index = KevsRobots::SnakieParts.fetch(->(msg) { warn msg })
  abort "Couldn't read #{KevsRobots::SnakieParts::RAW}index.json" unless index
  File.write(out, JSON.pretty_generate(index) + "\n")
  puts "#{index['parts'].size} parts written to #{out}"
end
